// pc_engine.cpp -- see pc_engine.h
#include "pc_engine.h"
#include "pc_cutoff.h"
#include "pc_profile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
namespace pc {
// ---------------------------------------------------------------- helpers
static inline bool fin(float v) { return v == v && v - v == 0.0f; }
// now - since, 음수(약간 미래 / 비교 순서 역전)는 0.  uint32 롤오버 안전.
static inline uint32_t elapsedMs(uint32_t now, uint32_t since) {
  int32_t d = (int32_t)(now - since);
  return d < 0 ? 0u : (uint32_t)d;
}
// 샘플 나이. 다른 태스크가 tick 의 now 보다 약간 늦은 시각으로 찍은 샘플(<= 1 s 미래)은 0, 그보다 먼 미래는 사용 불가로 본다.
static inline uint32_t sampleAge(uint32_t now, uint32_t t) {
  int32_t d = (int32_t)(now - t);
  if (d >= 0) return (uint32_t)d;
  if (d >= -1000) return 0u;
  return 0xFFFFFFFEu;
}
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
Engine::Engine(Actuator& act, bool output_enabled)
    : act_(act), out_en_(output_enabled), stop_pending_(false), stop_reason_(0), gate_(0), servo_us_(0),
      neutral_a_(1500), stop_requests_(0), stop_epoch_(0) {
  identify_.setQualification(&qual_);
  setState(RunState::Stopped); source_ = RunSource::None; fault_ = Fault::None; last_stop_ = StopReason::Boot;
  btn_down_ = false; btn_prev_ = false; last_tick_ = 0;
  manual_target_ = 0.0f; target_ = 0.0f;
  prog_ = PreparedProgram();
  prog_dur_ms_ = 0; prog_delay_ms_ = 0; run_start_ms_ = 0; phase_ = ProgPhase::None; elapsed_ms_ = 0;
  ctl_ = C_WAIT; move_dir_ = 0; pulse_start_ = 0; pulse_len_ms_ = 0; settle_end_ = 0; pulse_tripped_ = false;
  last_pulse_dir_ = 0; last_pulse_start_ = 0; last_pulse_end_ = 0; last_pulse_active_ = false;
  jog_pending_ = false; jog_dir_ = Dir::Open; jog_ms_ = 0; hold_active_ = false; hold_since_ = 0;
  p_have_ = false; p_fail_ = 0; p_last_seq_ = 0; p_bad_ = false; p_bad_since_ = 0;
  gauge_mm_ = 0.0f; gauge_ok_ = false;
  ch_ = 0; cn_ = 0; c_overflow_ = false; cur_dropped_ = 0;
  c_have_ = false; refused_blocked_ = 0;
  cal_start_ = 0; cal_last_seq_ = 0; cal_have_seq_ = false; cal_n_ = 0; cal_sum_ = 0.0; cal_first_ = 0; cal_min_ = 0;
  cal_max_ = 0; cal_done_pending_ = false;
  refusal_ = "";
  hook_ = 0; hook_ctx_ = 0;
}
// ---------------------------------------------------------------- 출력 경로
bool Engine::gateAcquire() {
  for (int i = 0; i < 4000; i++) {
    uint8_t e = 0;
    if (gate_.compare_exchange_weak(e, 1, std::memory_order_acquire)) return true;
  }
  return false;
}
// Limit codes: 0 original pulse, 1 current, 2 pressure, 3 enclosing phase.
uint32_t Engine::tuneWallLeft(uint32_t now,uint32_t cap) const {
  auto bound=[&](uint32_t start,uint32_t ms){const uint32_t age=elapsedMs(now,start);const uint32_t left=age<ms?ms-age:0;if(left<cap)cap=left;};
  if(tune_.phase==TunePhase::Align)bound(al_t0_,kAlignWallMs);
  return cap;
}
NativePlan Engine::tunePlan(uint32_t now,uint32_t wall,int us,int8_t dir,uint8_t* limit) const {
  NativePlan p;p.epoch=command_epoch_;p.anchor_ms=now;p.on_ms=p.period_ms;p.direction=dir;p.on_us=us;p.neutral_us=s_.neutral_us;p.session_ms=wall;
  uint32_t lease=wall;
  // Reject future-dated acquisitions at the final clock. Age comes from the
  // acquisition itself, not the tick or a repeated read of the same sample.
  const int32_t ca=(int32_t)(now-c_.t_ms),pa=(int32_t)(now-p_.t_ms);
  const uint32_t cl=ca>=0&&(uint32_t)ca<kCurrentFreshMs?kCurrentFreshMs-ca:0;
  const uint32_t pl=pa>=0&&(uint32_t)pa<kPressureFreshMs?kPressureFreshMs-pa:0;
  if(cl<lease){lease=cl;*limit=1;}
  if(pl<lease){lease=pl;*limit=2;}
  // Preserve R6 tie accounting; an equal freshness wall never authorizes
  // a neutral tail beyond that protection deadline.
  p.neutral_at_session_end=*limit==0&&cl>wall&&pl>wall;
  p.lease_ms=lease;return p;
}
void Engine::tuneRetireOutput(uint32_t now){
  act_.tuneRetire(command_epoch_);
  noteOutputRetired(now);
}
void Engine::noteOutputRetired(uint32_t now){
  tune_leased_=false;
  noteNeutralTail(now);
  safe_edge_=now;
  move_dir_=0;last_pulse_active_=false;last_pulse_end_=now;
}
void Engine::noteNeutralTail(uint32_t now){
  neutral_tail_=act_.controlNeutralPending();
  const int us=neutral_tail_?neutral_a_.load(std::memory_order_relaxed):0;
  qual_.edge(false,now,outputNow());qual_.event(us?qNeutral:qDetach,now);
  servo_us_.store(us,std::memory_order_relaxed);tdCmd(us?kEvNeutral:kEvDetach,us,0,now);
}
static bool ordinaryStop(StopReason why){
  return why==StopReason::User||why==StopReason::Back||why==StopReason::Remote||why==StopReason::Console;
}
bool Engine::tuneLeaseTick(uint32_t now,bool renew){
  if(!tune_leased_)return true;
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())return false;
  // A newly acquired sample after a missed lease is not authority to restart.
  if((int32_t)(now-tune_lease_end_)>=0){
    const uint8_t limit=tune_lease_limit_;
    const auto expiry=act_.tuneExpiry(command_epoch_);
    // Do not call a lost/undispatched alarm a normally completed exposure.
    // The timestamp is the planned register cutoff, not a measured pad edge.
    tuneRetireOutput(expiry==TuneExpiry::NotExpired?now:tune_lease_end_);
    if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())return false;
    if(limit==1){enterFault(Fault::CurrentStale,now);return false;}
    if(limit==2){finishTune(false,"압력 무효 또는 오래됨",now,kTdPressure);return false;}
    if(limit==3){finishTune(false,"시험 구간 시간 한도",now,kTdPulseTime);return false;}
    if(expiry==TuneExpiry::NotExpired){enterFault(Fault::Output,now);return false;}
    return true; // the phase consumer records a full rectangle from the original edge
  }
  if(!renew)return true;
  Fault current_fault=Fault::CurrentStale;
  if((int32_t)(c_.t_ms-tune_c_t_)<0||!motorCurrentReady(now,&current_fault,true)){
    tuneRetireOutput(now);enterFault(current_fault,now);return false;
  }
  if(!tuneContext()||!pressureUsable(now)||(int32_t)(now-p_.t_ms)<0||(int32_t)(p_.t_ms-tune_p_t_)<0){
    tuneRetireOutput(now);finishTune(false,"시험 구동 압력 유효성 상실",now,kTdPressure);return false;
  }
  // An already observed pressure crossing needs retirement, not a fresh
  // lease. Hard validity/expiry checks above still take precedence.
  if(tunePressureCut()||simple_.pressure_bad)return true;
  // Above-threshold current never grants a new edge. An independently
  // finite ordinary rectangle may only renew on a fresh attributed sample.
  if(PC_CORE_MINIMAL&&motion_cur_.ma>=s_.trip_ma&&
     !ordinaryCurrentContinuation(now,move_dir_,servo_us_.load(std::memory_order_relaxed)))return true;
  const bool new_current=c_.seq!=tune_c_seq_&&(int32_t)(c_.t_ms-tune_c_t_)>0;
  const bool new_pressure=p_.seq!=tune_p_seq_&&(int32_t)(p_.t_ms-tune_p_t_)>0;
  if((c_.t_ms!=tune_c_t_&&!new_current)||(p_.t_ms!=tune_p_t_&&!new_pressure)||(!new_current&&!new_pressure))return true;
  const uint32_t wall=tune_wall_end_-now;
  uint8_t limit=tune_wall_end_==pulse_start_+pulse_len_ms_?0:3;
  const auto plan=tunePlan(now,wall,servo_us_.load(std::memory_order_relaxed),move_dir_,&limit);
  if((int32_t)(now+plan.lease_ms-tune_lease_end_)<=0)return true; // repeated evidence cannot move the alarm
  if(!act_.tuneRenew(plan,now)){
    if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())return false;
    tuneRetireOutput(outputNow());finishTune(false,"시험 구동 타이머 갱신 거부",now,kTdPulseTime);return false;
  }
  tune_lease_end_=now+plan.lease_ms;tune_lease_limit_=limit;
  tune_c_t_=c_.t_ms;tune_p_t_=p_.t_ms;tune_c_seq_=c_.seq;tune_p_seq_=p_.seq;
  return true;
}
Engine::MoveDecision Engine::writeMove(int us, uint32_t now, int8_t dir, bool cached_close,uint32_t tune_ms) {
  MoveDecision decision;decision.at=outputNow();decision.epoch=command_epoch_;decision.observed_epoch=inputEpoch();decision.mask=kRfGate;
  const uint32_t input_at=now;
  if (!out_en_) return decision;
  if (hook_) hook_(hook_ctx_, 1);
  if (!gateAcquire()) { decision.at=outputNow();tdRefuse(decision.mask,decision.at);return decision; }
  // R15A: this clock is AFTER owner-lock wait, all fit work, test hook and gate wait.
  now = outputNow();updatePressureDerived(now);
  const bool pressure_ready=(state_==RunState::Jog&&!goal_active_)||pressureUsable(now); // legacy jog is current-qualified, not pressure-dependent
  const bool budget=!tune_active_ || tune_.phase!=TunePhase::OpenObserve || cached_close || elapsedMs(now,tune_phase_start_)<60000;
  const bool renewal=contDrive()&&dir==move_dir_;
  const bool segment_ready=tune_active_||state_!=RunState::Run||ctl_!=C_PULSE||
    (elapsedMs(now,seg_start_)<pulse_len_ms_&&elapsedMs(now,seg_start_)<kHardPulseCapMs);
  const bool goal_ready=!goal_active_||(elapsedMs(now,goal_.t0)<goal_wall_ms_&&
    (dir>0?gauge_mm_<goal_.target:gauge_mm_>goal_.target));
  bool ok = false;
  decision.at=now;decision.epoch=command_epoch_;decision.observed_epoch=inputEpoch();
  uint16_t mask=refuseMask(now,decision.observed_epoch,decision.fault);
  const bool neutral_wait=PC_CORE_MINIMAL&&tune_active_&&!act_.controlNeutralReady();
  if(neutral_wait&&!mask){decision.fresh=4;mask|=kRfGate;}
  if(renewal)mask&=(uint16_t)~kRfRender;
  if(!pressure_ready)mask|=kRfPressure;
  if(tune_active_&&!tuneContext())mask|=kRfContext;
  if(ep_.blocked(dir>0?Dir::Open:Dir::Close))mask|=kRfEndpoint;
  if(!budget||!segment_ready)mask|=kRfDeadline;
  if(!goal_ready)mask|=kRfGoal;
  // Simple Tune probes use the configured operating ceiling, not the
  // placement setpoint. Legacy Tune and factory-P placement keep their gate.
  if(dir==1 && tune_active_ &&
     !(simple_.stage==SimpleReference?simpleOpenReady(now):tuneOpenReady(now)))mask|=kRfGoal;
  if(dir<0&&tune_active_&&simple_.stage==SimpleReference&&gauge_mm_<=0)mask|=kRfGoal;
  decision.mask=mask;
  if(mask&kRfStop)decision.code=kTdStop;
  else if(mask&(kRfEpoch|kRfContext|kRfQualification|kRfMaint|kRfRender|kRfStorage|kRfRecovery|kRfGate))decision.code=kTdBadState;
  else if(mask&kRfPressure)decision.code=kTdPressure;
  else if(mask&kRfCurHealth)decision.code=kTdFault;
  else if(mask&kRfCurTrip)decision.code=kTdTrip;
  else if(mask&kRfDeadline)decision.code=kTdPulseTime;
  else if(mask&(kRfEndpoint|kRfGoal))decision.code=kTdNoNewInfo;
  else decision.code=kTdOk;
  if((mask&(kRfPressure|kRfCurHealth))&&!(mask&(uint16_t)~(kRfPressure|kRfCurHealth))&&
     pressureUsable(input_at)&&motorCurrentReady(input_at,nullptr,true)&&motion_cur_.ma<s_.trip_ma)
    decision.fresh=(uint8_t)((mask&kRfPressure?1:0)|(mask&kRfCurHealth?2:0));
  if (!mask) {
    move_edge_=now;
    if(tune_active_){
      const uint32_t wall=tuneWallLeft(now,tune_ms);
      uint8_t limit=wall<tune_ms?3:0;
      const auto plan=tunePlan(now,wall,us,dir,&limit);
      const auto pub=plan.lease_ms?act_.tunePublish(plan,now):BoundedPublish::Refused;
      if(pub!=BoundedPublish::Applied){
        const bool stopped=stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch();
        decision.mask=stopped?kRfStop:!wall?kRfDeadline:(limit==1&&!plan.lease_ms?kRfCurHealth:limit==2&&!plan.lease_ms?kRfPressure:kRfGate);
        if(decision.mask==kRfGate&&pub==BoundedPublish::Preparing)decision.fresh=4; // no route; retry through the original observation budget
        decision.code=stopped?kTdStop:decision.mask==kRfCurHealth?kTdFault:decision.mask==kRfPressure?kTdPressure:pub==BoundedPublish::Preparing?kTdBadState:kTdPulseTime;
        decision.fault=Fault::CurrentStale;
        tdRefuse(decision.mask,decision.at);gateRelease();return decision;
      }
      tune_leased_=true;tune_wall_end_=now+wall;tune_lease_end_=now+plan.lease_ms;tune_lease_limit_=limit;
      tune_c_t_=c_.t_ms;tune_p_t_=p_.t_ms;tune_c_seq_=c_.seq;tune_p_seq_=p_.seq;
    }else act_.servoUs(us);
    qual_.edge(true,now,outputNow());qual_.event(qMove,now);
    neutral_tail_=false;servo_us_.store(us, std::memory_order_relaxed);
    ok = true;
    tdCmd(kEvMove, us, dir,now);
    // HAL entry/return bracket is software provenance, NOT an electrical edge.
    const uint32_t returned_at=outputNow();uint16_t post=0;
    if(qualification_hold_.load())post|=kRfQualification;
    if((maintenance_.load() || pairing_hold_.load()))post|=kRfMaint;
    if(!renewal&&render_hold_.load())post|=kRfRender;
    if(storage_hold_.load())post|=kRfStorage;
    if(recovery_hold_.load())post|=kRfRecovery;
    if(stop_pending_.load(std::memory_order_seq_cst))post|=kRfStop;
    const uint32_t returned_epoch=inputEpoch();if(command_epoch_!=returned_epoch)post|=kRfEpoch;
    if(post) {
      decision.mask=post;decision.at=returned_at;decision.observed_epoch=returned_epoch;
      decision.code=(post&kRfStop)?kTdStop:((post&kRfDeadline)?kTdPulseTime:kTdBadState);
      const int neutral = neutral_a_.load(std::memory_order_relaxed);
      const uint32_t t=returned_at;
      if(tune_active_){tuneRetireOutput(t);tdRefuse(decision.mask,decision.at);gateRelease();return decision;}
      const int safe=PC_CORE_MINIMAL?0:neutral;
      act_.servoUs(safe);
      qual_.edge(false,t,outputNow());qual_.event(safe?qNeutral:qDetach,t);
      servo_us_.store(safe, std::memory_order_relaxed);
      tdCmd(safe?kEvNeutral:kEvDetach, safe, 0,t);
      tdRefuse(decision.mask,decision.at);
      ok = false;
    }
  } else {
    tdRefuse(decision.mask,decision.at);
  }
  gateRelease();
  decision.applied=ok;
  return decision;
}
void Engine::writeSafe(int us) {
  if (!out_en_) return;
  neutral_tail_=false;
  bool got = gateAcquire();
  safe_edge_=outputNow();
  act_.servoUs(us);
  qual_.edge(false,safe_edge_,outputNow());qual_.event(us==0?qDetach:qNeutral,safe_edge_);
  servo_us_.store(us, std::memory_order_relaxed);
  tdCmd(us == 0 ? kEvDetach : kEvNeutral, us, 0,safe_edge_);
  if (got) gateRelease();
}
void Engine::toNeutral() { writeSafe(neutral_a_.load(std::memory_order_relaxed)); }
int Engine::pulseUs(Dir d) const {
  return pulseWidth(d,tune_active_&&tune_off_us_?tune_off_us_:s_.pulse_us);
}
int Engine::pulseWidth(Dir d,uint16_t off) const {
  const bool plus=(d==Dir::Open)!=s_.invert_dir;
  int us=(int)s_.neutral_us+(plus?(int)off:-(int)off);
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  return us;
}
void Engine::requestStop(StopReason why) {
  qual_.event(qStopRequest,outputNow());
  struct Stop { Engine* engine; StopReason reason; } ctx{this,why};
  auto publish=[](void* raw){
    const auto& stop=*static_cast<Stop*>(raw);
    stop.engine->stop_requests_.fetch_add(1, std::memory_order_seq_cst);
    stop.engine->stop_reason_.store((uint8_t)stop.reason, std::memory_order_release);
    stop.engine->stop_pending_.store(true, std::memory_order_seq_cst);
  };
  if (!out_en_) { publish(&ctx); return; }
  if(PC_CORE_MINIMAL&&ordinaryStop(why))act_.controlNeutralStop(inputEpoch(),neutral_a_.load(std::memory_order_relaxed),publish,&ctx);
  else act_.controlStop(publish,&ctx); // physical emergency, fault, update, calibration: hard inhibit
  const bool got = gateAcquire();
#if !PC_CORE_MINIMAL
  if (!tune_output_mode_.load(std::memory_order_seq_cst) && !fe_trial_.load(std::memory_order_seq_cst) && servo_us_.load(std::memory_order_relaxed) != 0) {    // trial STOP is detach only; no legacy LEDC reattach
    // 분리 상태면 건드리지 않는다(불필요한 부착 방지)
    const int n = neutral_a_.load(std::memory_order_relaxed);
    const uint32_t t=outputNow();
    act_.servoUs(n);
    qual_.edge(false,t,outputNow());qual_.event(qNeutral,t);xs_t_.store(t);
    servo_us_.store(n, std::memory_order_relaxed);
    xs_us_.store(n, std::memory_order_relaxed);        // lock-free mirror; tick() turns it into a diagnostic event
    xs_n_.fetch_add(1, std::memory_order_release);
  }
#endif // Core STOP keeps the native pad cut; never reattach a neutral carrier.
  if (got) gateRelease();
}
// ---------------------------------------------------------------- 수명/설정
void Engine::begin(uint32_t now_ms, const Settings& s) {
  last_tick_=now_ms;
  s_ = s;
  neutral_a_.store(s.neutral_us, std::memory_order_relaxed);
  setState(RunState::Stopped); source_ = RunSource::None; fault_ = Fault::None; last_stop_ = StopReason::Boot;
  phase_ = ProgPhase::None; move_dir_ = 0; ctl_ = C_WAIT; hold_active_ = false;
  if (out_en_) writeSafe(0); // boot: the same single detached HAL call, with software-edge provenance
}
bool Engine::setSettings(const Settings& s) {
  if (state_ == RunState::Run || state_ == RunState::Jog || state_ == RunState::Cal) return false;
  if (s.cur_zero_acquired != s_.cur_zero_acquired || s.cur_zero_mv != s_.cur_zero_mv ||
      s.cur_mid_mv != s_.cur_mid_mv || s.cur_mv_per_a != s_.cur_mv_per_a || s.cur_divider != s_.cur_divider ||
      s.ack_current_nominal != s_.ack_current_nominal) {
    motion_cur_ = MotionCurrentLpf(); ch_=cn_=0; c_protected_have_=false;
  }
  s_ = s;
  neutral_a_.store(s.neutral_us, std::memory_order_relaxed);
  return true;
}
// ---------------------------------------------------------------- 센서 판정
bool Engine::pressureSensorOk(const PressureSample& p) const {
  if (!p.valid || !fin(p.pipe_abs_pa)) return false;
  if (p.atm_valid && !fin(p.atm_abs_pa)) return false;
  if (s_.atm_addr != 0 && !p.atm_valid) return false;
  if (s_.atm_addr != 0 && s_.atm_addr == s_.pipe_addr) return false;   // R322 (g): saved with a warning, but one device cannot give a gauge (fail-closed)       // 대기 센서가 설정돼 있는데 값이 없으면 게이지 불가(fail-closed)
  return true;
}
bool Engine::zeroOk(const PressureSample& p) const { return p.atm_valid || s_.zero_valid; }
bool Engine::gaugeOf(const PressureSample& p, float* gauge_pa) const {
  if (!pressureSensorOk(p)) return false;
  float v = p.pipe_abs_pa;
  if (p.atm_valid) v -= p.atm_abs_pa;
  if (s_.zero_valid) v -= s_.zero_offset_pa;
  *gauge_pa = v;
  return fin(v);
}
bool Engine::quietOutput(){
  return move_dir_==0&&(servo_us_.load(std::memory_order_relaxed)==0||
         (PC_CORE_MINIMAL&&neutral_tail_&&act_.controlNeutralPending()));
}
bool Engine::detachForService(){
  if(state_!=RunState::Stopped||!quietOutput()||backoffActive()||stop_pending_.load())return false;
  if(neutral_tail_||act_.controlNeutralPending()){
    act_.controlRevoke();writeSafe(0);hold_active_=false;
  }
  return servo_us_.load(std::memory_order_relaxed)==0&&!act_.controlNeutralPending();
}
bool Engine::pressureUsable(uint32_t now) const {
  float pa;
  return p_have_ && gaugeOf(p_, &pa) && zeroOk(p_) && sampleAge(now, p_.t_ms) <= kPressureFreshMs;
}
bool Engine::currentHealthy(uint32_t now, Fault* why, bool for_start) const {
  Fault dummy;
  if (!why) why = &dummy;
  if (!c_have_ || sampleAge(now, c_.t_ms) > kCurrentFreshMs) { *why = Fault::CurrentStale; return false; }
  const CurrentQual q = currentQualOf(c_, s_);
  if (q == CurrentQual::Invalid) { *why = Fault::CurrentInvalid; return false; }
  if (for_start && q == CurrentQual::Nominal && !s_.ack_current_nominal) { *why = Fault::CurrentInvalid; return false; }
  return true;
}
bool Engine::motorCurrentReady(uint32_t now, Fault* why, bool for_start) const {
  if (!currentHealthy(now, why, for_start)) return false;
  if (motion_cur_.ready && !c_overflow_ && motion_cur_.seq == c_.seq && motion_cur_.last == c_.t_ms &&
      (int32_t)(now - motion_cur_.last) >= 0 && fin(motion_cur_.ma)) return true;
  if (why) *why = Fault::CurrentStale;
  return false;
}
void Engine::updatePressureDerived(uint32_t now) {
  float pa;
  gauge_ok_ = p_have_ && gaugeOf(p_, &pa);
  gauge_mm_ = gauge_ok_ ? pa / kPaPerMmH2O : 0.0f;
}
void Engine::onPressure(const PressureSample& p) {
  const uint32_t now=outputNow();qual_.sensor(0,p.t_ms,now);
  simplePressure(p,now);
  tuneSwingSample(p,now);
  tunePressureSample(p,now);
  const bool seq_new = !p_have_ || p.seq != p_last_seq_;
  p_ = p;
  p_have_ = true;
  if (seq_new) {
    p_last_seq_ = p.seq;
    if (!pressureSensorOk(p)) { if (p_fail_ < 0xFFFFFFF0u) p_fail_++; }
    else p_fail_ = 0;
    trSample(p);
    // R22F: the rate-settle consumer sees every fresh valid sample in order, also when several arrive between two ticks
    if(tune_active_&&tune_.phase==TunePhase::RateSettle){float pa;
      if(pressureSensorOk(p)&&gaugeOf(p,&pa)){if(rsq_n_<kRsQ)rsq_[rsq_n_++]={p.t_ms,pa/kPaPerMmH2O,p.seq};else if(rsq_ovf_<0xFF)++rsq_ovf_;}}
  } else trDup();
  // 영점 보정 수집: 신선(시작 이후) + 서로 다른 seq + 유효
  if (state_ == RunState::Cal && cal_.kind == CalKind::PressureZero && cal_.phase == CalPhase::Running && seq_new &&
      pressureSensorOk(p) && (int32_t)(p.t_ms - cal_start_) >= 0 &&
      (!cal_have_seq_ || (int32_t)(p.seq - cal_last_seq_) > 0)) {
    const float v = p.pipe_abs_pa - (p.atm_valid ? p.atm_abs_pa : 0.0f);
    if (cal_n_ == 0) { cal_first_ = v; cal_min_ = v; cal_max_ = v; cal_sum_ = 0.0; }
    cal_sum_ += (double)(v - cal_first_);
    if (v < cal_min_) cal_min_ = v;
    if (v > cal_max_) cal_max_ = v;
    cal_n_++;
    cal_last_seq_ = p.seq;
    cal_have_seq_ = true;
    cal_.progress = (uint8_t)cal_n_;
  }
}
void Engine::onCurrent(const CurrentSample& c) {
  if(simple_.stage!=SimpleOff)simpleCurrent(c,outputNow());
#if PC_CORE_MINIMAL
  // ADC completed before App's state lock. The old row must not seed a new
  // command's LPF or protection if STOP/replacement won the wait.
  if(c.native_epoch_bound&&c.native_epoch!=inputEpoch())return;
#endif
  qual_.sensor(1,c.t_ms,outputNow());
  if (filteredTravel() && move_dir_ && !bo_active_ && !bo_pending_ && c_have_ &&
      (c.seq != c_.seq+1u || !elapsedMs(c.t_ms,c_.t_ms) || elapsedMs(c.t_ms,c_.t_ms)>=kFeFreshMs))
    fe_discontinuity_ = true;
  c_ = c;
  c_have_ = true;
  if (cn_ == 32) {
    const bool protected_row=c_protected_have_ && (int32_t)(cring_[ch_].seq-c_protected_seq_)<=0;
    if (protected_row) c_aw_trimmed_=true;
    else c_overflow_=true;
    ch_=(ch_+1)%32; --cn_; ++cur_dropped_; ctrace_.ringDrop();
  }
  const CurrentQual q=currentQualOf(c,s_);
  const float ma=q==CurrentQual::Invalid?NAN:fabsf(currentMa(c.pin_mv,s_));
  if (c_overflow_) motion_cur_=MotionCurrentLpf();
  if (motion_cur_.push(c.t_ms,c.seq,ma)) {
    motion_cur_gap_=true; ch_=cn_=0; c_protected_have_=false;
  }
  const unsigned slot=(ch_+cn_)%32;
  cring_[slot]=c; cring_ma_[slot]=motion_cur_.ready?motion_cur_.ma:NAN;
  ++cn_;
}
// ---------------------------------------------------------------- 전류: 트립/무효
void Engine::drainCurrent(uint32_t now) {
  // Loss of chronology while driving cannot be replaced by a raw peak or
  // replayed as a filter update. An owned bounded escape remains separate.
  if (!bo_active_&&!bo_pending_ && ((filteredTravel() && fe_discontinuity_) ||
      (move_dir_ && (motion_cur_gap_ || c_overflow_)))) {
    fe_ = FilteredEndpoint();
    enterFault(Fault::CurrentStale, now); // ambiguous chronology must not earn an endpoint
  }
  // Protection consumes each sample once; the same fixed ring retains chronological
  // cells until the next pressure interval consumes AW. No high-total shortcut.
  for(unsigned i=0;i<cn_;++i){const unsigned slot=(ch_+i)%32;const CurrentSample& sample=cring_[slot];
    if(!c_protected_have_||(int32_t)(sample.seq-c_protected_seq_)>0){
      ctraceAdd(sample,false);processCurrent(sample,cring_ma_[slot],now);c_protected_seq_=sample.seq;c_protected_have_=true;
    }}
  if(!(!tune_active_&&state_==RunState::Run)){ch_=cn_=0; c_aw_trimmed_=false;}
  if (c_overflow_) { motion_cur_=MotionCurrentLpf(); ch_=cn_=0; c_aw_trimmed_=true; }
  c_overflow_=false; motion_cur_gap_=false;
}
bool Engine::ordinaryLive(uint32_t now,int8_t dir,uint16_t us) const {
  return move_dir_==dir&&dir&&us&&us!=s_.neutral_us&&out_en_&&!btn_down_&&fault_==Fault::None&&
    !qualification_hold_.load()&&!storage_hold_.load()&&!recovery_hold_.load()&&!maintenance_.load()&&!pairing_hold_.load()&&
    !stop_pending_.load(std::memory_order_seq_cst)&&command_epoch_==inputEpoch()&&
    ((state_==RunState::Jog&&!goal_active_&&dir<0)||pressureUsable(now))&&
    act_.tripSelectionLive(command_epoch_,dir,us);
}
bool Engine::ordinaryCurrentContinuation(uint32_t now,int8_t dir,uint16_t us) const {
  return c_.native_drive_live&&c_.native_epoch_bound&&c_.native_epoch==command_epoch_&&
    c_.drive_dir==dir&&c_.drive_us==us&&sampleAge(now,c_.t_ms)<kFeFreshMs&&
    ordinaryLive(now,dir,us)&&act_.nativeStamp()==c_.native_stamp;
}
void Engine::processCurrent(const CurrentSample& c, float decision_ma, uint32_t now) {
  const CurrentQual q = currentQualOf(c, s_);
  if (state_ == RunState::Cal && cal_.kind == CalKind::CurrentZero && cal_.phase == CalPhase::Running) calAddCurrent(c, q);
#if PC_CORE_MINIMAL
  if(bo_active_||bo_pending_){
    // Reverse current is observation only, even on an invalid row or gap.
    if(bo_active_&&q!=CurrentQual::Invalid&&c.provenance==1&&c.drive_kind==1&&
       c.drive_dir==-bo_st_.hit&&c.drive_us==bo_st_.us&&(int32_t)(c.t_ms-bo_st_.t0)>0){
      const float ma=fabsf(currentMa(c.pin_mv,s_));
      if(ma>bo_st_.peak_ma)bo_st_.peak_ma=ma;
    }
    return;
  }
  if(c.native_epoch_bound&&c.native_epoch!=inputEpoch())return;
  const bool active=(state_==RunState::Run||state_==RunState::Jog)&&move_dir_;
  if(!active||stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch()){
    if(!active&&q!=CurrentQual::Invalid){const auto raw=currentMa(c.pin_mv,s_);ep_.evalIdle(raw,s_.trip_ma);ctrace_.idle(c,raw,s_.trip_ma);}
    dwell_=EndpointDwell();return;
  }
  now=outputNow();
  // Ordinary output limits beat qualification even on the exact dwell row.
  if(direct_on_&&(direct_release_||(direct_.kind==kDkHold&&(int32_t)(now-direct_hold_until_)>=0)||
      elapsedMs(now,direct_.t_req)>=directForwardWallMs()||
      (direct_lease_&&elapsedMs(now,direct_obs_t_)>=direct_lease_))){dwell_=EndpointDwell();return;}
  if(q==CurrentQual::Invalid){ctrace_.verdict(kCvInvalidFault);enterFault(Fault::CurrentInvalid,now);return;}
  if(!fin(decision_ma)||(int32_t)(now-c.t_ms)<0||sampleAge(now,c.t_ms)>=kCurrentFreshMs){
    dwell_=EndpointDwell();enterFault(Fault::CurrentStale,now);return;
  }
  const float raw=currentMa(c.pin_mv,s_);
  const bool coherent=c.native_drive_live&&c.native_epoch_bound&&c.native_epoch==command_epoch_&&
    c.drive_dir==move_dir_&&last_pulse_active_&&(int32_t)(c.t_ms-last_pulse_start_)>=0&&
    act_.tripSelectionLive(command_epoch_,c.drive_dir,c.drive_us)&&act_.nativeStamp()==c.native_stamp;
  if(tune_active_)tdCurrent(raw,coherent);
  if(!coherent){dwell_=EndpointDwell();return;}
  const Dir dir=c.drive_dir>0?Dir::Open:Dir::Close;
  ep_.onPulseApplied(dir); // only an effective ordinary opposite output releases a latch
  ep_.observe(raw);
  if(direct_on_){direct_.decision_lpf_ma=decision_ma;direct_.decision_lpf_seq=c.seq;direct_.ran=true;}
  if(sampleAge(now,c.t_ms)>=kFeFreshMs||!ordinaryLive(now,c.drive_dir,c.drive_us)||decision_ma<s_.trip_ma){
    ctrace_.verdict(kCvBelow);if(direct_on_)direct_.over_ms=0;dwell_=EndpointDwell();return;
  }
  ctrace_.verdict(kCvTolerated);
  const auto dt=elapsedMs(c.t_ms,dwell_.last);
  if(dwell_.dir!=c.drive_dir||dwell_.us!=c.drive_us||dwell_.epoch!=c.native_epoch||
     dwell_.stamp!=c.native_stamp||c.seq!=dwell_.seq+1u||!dt||dt>=kFeFreshMs){
    dwell_.since=c.t_ms;
  }
  dwell_.dir=c.drive_dir;dwell_.us=c.drive_us;dwell_.epoch=c.native_epoch;
  dwell_.stamp=c.native_stamp;dwell_.seq=c.seq;dwell_.last=c.t_ms;
  const auto over=elapsedMs(c.t_ms,dwell_.since);
  if(direct_on_)direct_.over_ms=over;
  if(over<kFeDwellMs||c.seq!=c_.seq)return;
  if(act_.retireEndpointSelection(command_epoch_,c.drive_dir,c.drive_us,c.native_stamp)&&
     !stop_pending_.load(std::memory_order_seq_cst)&&command_epoch_==inputEpoch())
    coreRetreatBegin(dir,raw,now);
  dwell_=EndpointDwell();
  return;
#else
  if (filteredTravel()) {
    if (!bo_active_ && !bo_pending_) { filteredCurrent(c, q, decision_ma, now); return; }
    // Current is telemetry only during escape; only attributable reverse
    // acquisitions contribute a peak. Invalid/gapped rows remain in trace.
    if (bo_active_ && q==CurrentQual::Zeroed && c.provenance==1 && c.drive_kind==2 &&
        c.drive_dir==-direct_.dir && c.drive_us==bo_st_.us) {
      const float ma=currentMa(c.pin_mv,s_), a=fabsf(ma);
      ep_.observe(ma); if(a>bo_st_.peak_ma)bo_st_.peak_ma=a;
    }
    return;
  }
  if (bo_active_ || bo_pending_) {
    // The finite escape owns no current lease; keep these samples as telemetry.
    if (q != CurrentQual::Invalid) {
      const float ma = currentMa(c.pin_mv, s_);
      ep_.observe(ma); if (fabsf(ma) > bo_st_.peak_ma) bo_st_.peak_ma = fabsf(ma);
    }
    return;
  }
  if (q == CurrentQual::Invalid) {
    if (tune_active_ && td_.rec && td_.cur_invalid_n < 0xFFFFFFF0u) td_.cur_invalid_n++;
    // 구동 중(펄스 인가 중)에 들어온 무효 샘플: fail-closed
    if (move_dir_ != 0 && (state_ == RunState::Run || state_ == RunState::Jog) &&
        (int32_t)(c.t_ms - pulse_start_) >= 0) {
      ctrace_.verdict(kCvInvalidFault);   // Main115 MG90 follow-up: trace observation only
      enterFault(Fault::CurrentInvalid, now);
    }
    return;
  }
  const float ma = currentMa(c.pin_mv, s_);
  // A coherent native acquisition names the output that actually carried this
  // current. An output-only reverse need not share the ordinary PID direction.
  const bool native_capture = state_ == RunState::Run && !tune_active_ && c.provenance == 1;
  const bool native_drive = native_capture && (c.drive_kind == 1 || c.drive_kind == 2) && (c.drive_dir == 1 || c.drive_dir == -1);
  const bool in_window = (native_capture || (PC_CORE_MINIMAL&&c.provenance==1&&c.drive_kind==0)) ? native_drive :
                      (last_pulse_dir_ != 0 && (int32_t)(c.t_ms - last_pulse_start_) >= 0 &&
                       (last_pulse_active_ || (int32_t)(last_pulse_end_ - c.t_ms) >= 0));
  const bool in_win=in_window&&(!tune_leased_||(int32_t)(c.t_ms-tune_lease_end_)<0);
  if (tune_active_) tdCurrent(ma, in_win);
  if (!in_win) { ep_.evalIdle(ma, s_.trip_ma); ctrace_.idle(c, ma, s_.trip_ma); return; }   // Main115 LPF delta: idle spike log (observation only)
  if (!fin(decision_ma) || (int32_t)(now-c.t_ms)<0 || sampleAge(now,c.t_ms)>kCurrentFreshMs) {
    if (move_dir_ && (state_==RunState::Run || state_==RunState::Jog)) enterFault(Fault::CurrentStale,now);
    return;
  }
  ep_.observe(ma); // raw peak only; no amplitude decision
  const Dir d = (native_drive ? c.drive_dir : last_pulse_dir_) > 0 ? Dir::Open : Dir::Close;
  if (pulse_tripped_ && (!native_drive || ep_.blocked(d))) return;
  // Main115: a sample of THIS Manual direct operation's own drive (at or after its first applied edge) is classified by the startup guard:
  // protection, startup current and endpoint stay separate (pc_current.h StartGuard). Every other context keeps the line below.
  if (direct_on_ && state_ == RunState::Jog && d == direct_dir_ && sg_.begun() && (int32_t)(c.t_ms - sg_.tFirst()) >= 0) {
    directCurrent(d, ma, decision_ma, c, now, native_drive || last_pulse_active_);
    return;
  }
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_!=inputEpoch()) return;
  // General ordinary protection uses the saved FILTERED threshold on the
  // first qualified in-window crossing. There is no qualified general band
  // for active endpoint dwell; this is a protective latch, never a reverse.
  if (decision_ma < s_.trip_ma) return;
  ep_.latchProtect(d);
  pulse_tripped_=true;
  if (tune_active_ && td_.rec && !td_.finalized) {
    td_.trip_kind = 1; td_.trip_ma = copysignf(decision_ma,ma); td_.trip_t = now;
    td_.trip_dir = (int8_t)(d == Dir::Open ? 1 : -1);
    td_.trip_phase = (uint8_t)tune_.phase; td_.trip_pulse_active = last_pulse_active_; td_.rev++;
  }
  if (last_pulse_active_ || native_drive) {
    if (!tune_active_) act_.controlRetire();
    tripEnd(now);
  }
#endif
}
// Filtered ordinary current: directional native acquisition only; ctrace is a read-only sibling.
void Engine::filteredCurrent(const CurrentSample& c, CurrentQual q, float decision_ma, uint32_t now) {
  if (!move_dir_) return; // No operation-owned filtered sample before the first edge.
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch()) return;
  if (elapsedMs(now,direct_.t_req) >= direct_.wall_ms) { directEnd(DirectOutcome::Watchdog,now); return; }
  if (q != CurrentQual::Zeroed) { ctrace_.verdict(kCvInvalidFault); enterFault(Fault::CurrentInvalid, now); return; }
  if (!fin(decision_ma) || (int32_t)(now-c.t_ms)<0 || sampleAge(now,c.t_ms) >= kFeFreshMs) { enterFault(Fault::CurrentStale, now); return; }
  const float ma=currentMa(c.pin_mv,s_), a=fabsf(ma);
  ep_.observe(ma);
  if (c.provenance!=1 || c.drive_kind!=1 || c.drive_dir!=direct_.dir || c.drive_us!=direct_.on_us ||
      (int32_t)(c.t_ms-last_pulse_start_)<0 || !last_pulse_active_) {
    enterFault(Fault::CurrentStale, now); return;
  }
  if (direct_dir_==Dir::Open && !pressureUsable(now)) { directEnd(DirectOutcome::PressureLost,now); return; }
  const auto v=fe_.update(c.t_ms,c.seq,a,last_pulse_start_,s_.trip_ma);
  if (v==FilteredEndpoint::Discontinuity) { enterFault(Fault::CurrentStale, now); return; }
  direct_.decision_lpf_ma=fe_.ma; direct_.decision_lpf_seq=fe_.seq;
  int selected=0; uint8_t kind=0;
  const bool close_hit=direct_.kind==kDkTravel && direct_dir_==Dir::Close && (int32_t)(c.t_ms-last_pulse_start_)>0 &&
    act_.normalSelected(&selected,&kind) && kind==1 && selected==direct_.on_us &&
    !stop_pending_.load(std::memory_order_seq_cst) && command_epoch_==inputEpoch();
  // Protection wins even if this row would also complete endpoint dwell.
  // A protective Full Close can be logically CLOSED without earning an
  // endpoint trip, reverse, or reference.
  if (decision_ma >= kFeProtectionMa) {
    direct_.decision_lpf_ma=decision_ma;
    direct_.fully_closed=close_hit && decision_ma>=s_.trip_ma;
    ep_.latchProtect(direct_dir_);
    direct_.end_ma=ma; ctrace_.verdict(kCvHardCurrent);
    directEnd(DirectOutcome::HardCurrent,now); return;
  }
  if (v==FilteredEndpoint::Continue) {
    ctrace_.verdict(a>=s_.trip_ma?kCvTolerated:kCvBelow); return;
  }
  direct_.end_ma=ma;
  if (v==FilteredEndpoint::StartupHigh) {
    direct_.fully_closed=close_hit;
    ep_.latchProtect(direct_dir_);
    ctrace_.verdict(kCvStartCurrent);
    directEnd(DirectOutcome::StartCurrent,now); return;
  }
  // Recheck the currently selected direction before granting the reverse phase.
  if (!act_.normalSelected(&selected,&kind) || kind!=1 || selected!=direct_.on_us) {
    enterFault(Fault::CurrentStale, now); return;
  }
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch()) return;
  if (close_hit) direct_.fully_closed=true;
  ep_.latchEndpoint(direct_dir_); ctrace_.verdict(kCvEndpoint);
  pulse_tripped_=true;
  if (backoffBegin(direct_dir_,kBcDirect,now)!=kBbOwned &&
      !stop_pending_.load(std::memory_order_seq_cst) && command_epoch_==inputEpoch())
    directEnd(DirectOutcome::EscapeFailed,now);
}
// General direct: retain the startup policy separately from v3 endpoint
// qualification. A high row without running evidence is protection, not an
// earned endpoint. A valid applied Full Close protective end has its separate
// logical CLOSED result but does not authorize an endpoint reverse.
void Engine::directCurrent(Dir d, float ma, float decision_ma, const CurrentSample& c, uint32_t now, bool pulse_active) {
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_!=inputEpoch()) return;
  if (direct_release_ || elapsedMs(now,direct_.t_req)>=direct_.wall_ms ||
      (direct_.kind==kDkHold && (int32_t)(now-direct_hold_until_)>=0)) return;
  if (pulse_active && elapsedMs(now,direct_obs_t_)>=direct_lease_) return;
  ep_.observe(ma);
  const StartPolicy p = startPolicyEffective(sp_, s_.trip_ma);
  int selected=0; uint8_t kind=0;
  const bool attributed = pulse_active && c.provenance==1 && c.drive_kind==1 && c.drive_dir==direct_.dir &&
    c.drive_us==direct_.on_us && (int32_t)(c.t_ms-last_pulse_start_)>0 &&
    act_.normalSelected(&selected,&kind) && kind==1 && selected==direct_.on_us &&
    command_epoch_==inputEpoch() && !stop_pending_.load(std::memory_order_seq_cst);
  if (attributed) direct_evidence_.push(c.t_ms,c.seq,fabsf(ma));
  const bool low_drive = attributed && direct_evidence_.ready && direct_evidence_.ma<s_.trip_ma-p.hyst_ma;
  const StartVerdict v=sg_.eval(c.t_ms,decision_ma,low_drive,s_.trip_ma,p,&ride_left_[dirIdx(d)]);
  if (decision_ma < s_.trip_ma) { ctrace_.verdict(kCvBelow); return; }
  // The startup helper supplies running evidence/trace only. Its tolerated
  // verdict cannot bypass the ordinary protection threshold or re-arm output.
  // Never mark a generic protective trip as a physical endpoint / fully closed,
  // and never automatically reverse without qualified endpoint evidence.
  const bool hard=sg_.ran()||v==kSvHardCurrent;
  ep_.latchProtect(d);
  direct_prot_kind_=hard?2:1;
  direct_.end_ma=ma;
  pulse_tripped_=true;
  direct_.fully_closed=false;
  ctrace_.verdict(!pulse_active?kCvLate:hard?kCvHardCurrent:kCvStartCurrent);
  if (pulse_active) directEnd(hard?DirectOutcome::HardCurrent:DirectOutcome::StartCurrent,now);
}
bool Engine::setStartPolicy(const StartPolicy& p) {
  if (direct_on_ || !startPolicyValid(p, s_.trip_ma)) return false;   // never changed under a running operation
  sp_ = p; ride_left_[0] = ride_left_[1] = p.ride_ms;
  return true;
}
void Engine::tripEnd(uint32_t now) {
  if(tune_active_)tuneRetireOutput(now);else writeSafe(0);
  move_dir_ = 0;
  last_pulse_active_ = false;
  last_pulse_end_ = now;
  // R22J298: the native latch inhibits ONLY this direction. The finite Tune
  // leg consumes its stopped edge below; no operation/epoch/PID/phase reset.
  if(tune_active_)return;
  if (state_ == RunState::Run) { ctl_ = C_SETTLE; settle_end_ = now + restMs(); }
  else if (state_ == RunState::Jog) {
    if (goal_active_) goalEnd(ep_.why(goal_dir_)==kEpProtect?GoalOutcome::CurrentLimit:GoalOutcome::EndpointTrip,now);
    else finishJog(now);
  }
}
// ---------------------------------------------------------------- 상태 전이
void Engine::beginHold(uint32_t now) { hold_active_ = true; hold_since_ = now; }
void Engine::handleStop(StopReason why, uint32_t now,bool keep_neutral) {
  tune_pressure_cut_=0;
  const bool trial=filteredTravel(), tune_pad=tune_output_mode_.load();
  const bool tail=PC_CORE_MINIMAL&&(ordinaryStop(why)||keep_neutral)&&act_.controlNeutralPending();
  if(!tail)act_.controlRevoke();
  act_.hybrid.clear();tune_leased_=false;
  backoffAbort(why == StopReason::Timed ? kBwDeadline : kBwStop, now);   // Main116: off already (revoke); interrupted, no endpoint reference, nothing replayed
  close_hint_=CloseHint();
  now=outputNow();if(why==StopReason::User||why==StopReason::Remote||why==StopReason::Back||why==StopReason::Console||why==StopReason::Button)qual_.event(qStopHandled,now);
  spd_.reset();
  if (goal_active_) { goalAccount(now); goal_active_ = false; goal_.active = false; goal_.outcome = GoalOutcome::Stopped; goal_.stop = why; goal_.t_end = now; }
  const bool repl=why==StopReason::Replaced;   // R22J: a newer accepted request replaced the run (no STOP): a Review result stays
  if(tune_active_){if(rp_.active)rateEndPend(8,now);td_.fin_stop=(uint8_t)why;lr322_|=kLrUserStop;meta322Fill(kTdStop);tdFinish(kTdStop,repl?"새 명령으로 대체됨":"취소됨: 자동 재개 없음",false,now);}   // R22H: a waiting plan ends unlaunched
  else if(tune_.phase==TunePhase::Review&&td_.run_id&&!repl){td_.cancelled_after_review=true;td_.rev++;}
  if(tune_active_ || (tune_.phase==TunePhase::Review&&!repl)){
    rp_.active=false;tune_active_=false;tune_.phase=TunePhase::Cancelled;
    if(tune_.persistence>=2)tuneStorageOutcome(tune_.persistence,true);
    else{tune_.persistence=0;tune_.spd_candidate=SpeedConfig();tune_.coeff_src=kMsNone;tune_.message=repl?"새 명령으로 대체됨":"취소됨: 자동 재개 없음";}
  }
  td_rate_=false;rate_row_open_=false;tune_off_us_=0;   // R22: no rate-stage routing/amplitude survives a stop
  identify_.cancel();
  stop_epoch_.fetch_add(1, std::memory_order_release);
  if (state_ != RunState::Fault) last_stop_ = why;
  if (state_ == RunState::Cal) {
    cal_.phase = CalPhase::Idle;
    cal_.msg = "취소됨";
    cal_done_pending_ = false;
    setState(RunState::Stopped);
    return;
  }
  if (state_ == RunState::Jog && jog_st_.outcome == JogOutcome::Active) {   // R22E
    jog_st_.outcome = JogOutcome::Stopped; jog_st_.t_end = now; if (jog_st_.t_start) jog_st_.delivered_ms = elapsedMs(now, jog_st_.t_start);
  }
  if (direct_on_) { directAccount(now); direct_.stop = why; directRecord(DirectOutcome::Stopped, now); direct_on_ = false; }   // Main113: interrupted, not an endpoint
  if (state_ == RunState::Run || state_ == RunState::Jog) {
    if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; }
    const int cur = servo_us_.load(std::memory_order_relaxed);
    if (PC_CORE_MINIMAL || trial || tune_pad) { if(tail)noteNeutralTail(now);else if(cur!=0)writeSafe(0);fe_trial_.store(false); }
    else if (cur != 0 && cur != neutral_a_.load(std::memory_order_relaxed)) toNeutral();
    move_dir_ = 0;
    ctl_ = C_WAIT;
    jog_pending_ = false;
    setState(RunState::Stopped);
    source_ = RunSource::None;
    phase_ = ProgPhase::None;
    if (prog_life_ != kPlNone || why == StopReason::Complete) ++prog_serial_;   // R22J142
    prog_life_ = kPlNone;
    if(tail)hold_active_=false;else beginHold(now);
  }
  tune_output_mode_.store(false);
  // Stopped: 움직이는 것이 없다. Fault: 래치 유지(ackFault 필요).
}
void Engine::enterFault(Fault f, uint32_t now) {
  const bool trial=filteredTravel(), tune_pad=tune_output_mode_.load();
  act_.controlRevoke();act_.hybrid.clear();tune_leased_=false;
  backoffAbort(kBwFault, now);   // Main116
  if (direct_on_) { directAccount(now); direct_.fault = f; directRecord(DirectOutcome::Fault, now); direct_on_ = false; }   // Main113: not an endpoint
  close_hint_=CloseHint();
  spd_.reset();
  if (goal_active_) { goalAccount(now); goal_active_ = false; goal_.active = false; goal_.outcome = GoalOutcome::Fault; goal_.fault = f; goal_.t_end = now; }
  const char* fm=f==Fault::Output?"PWM 출력 확인 실패로 중단":"센서 오류로 중단";   // R22E
  if(tune_active_){if(rp_.active)rateEndPend(8,now);td_.fin_fault=(uint8_t)f;meta322Fill(kTdFault);tdFinish(kTdFault,fm,false,now);tune_active_=false;tune_.phase=TunePhase::Failed;tune_.persistence=0;tune_.spd_candidate=SpeedConfig();tune_.coeff_src=kMsNone;tune_.message=fm;}
  else if(tune_.phase==TunePhase::Review&&tune_.persistence<2){tune_.phase=TunePhase::Cancelled;tune_.persistence=0;tune_.spd_candidate=SpeedConfig();tune_.coeff_src=kMsNone;tune_.message=fm;}
  if(jog_st_.outcome==JogOutcome::Active){jog_st_.outcome=JogOutcome::Fault;jog_st_.t_end=now;if(jog_st_.t_start)jog_st_.delivered_ms=elapsedMs(now,jog_st_.t_start);}
  td_rate_=false;rate_row_open_=false;tune_off_us_=0;   // R22: no rate-stage routing/amplitude survives a fault
  identify_.cancel();
  if (PC_CORE_MINIMAL || trial || tune_pad) { writeSafe(0); fe_trial_.store(false); }
  else if (servo_us_.load(std::memory_order_relaxed) != 0) toNeutral();
  tune_output_mode_.store(false);
  if (state_ == RunState::Cal) { cal_.phase = CalPhase::Failed; cal_.msg = "오류로 중단"; cal_done_pending_ = false; }
  if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; }
  move_dir_ = 0;
  ctl_ = C_WAIT;
  jog_pending_ = false;
  setState(RunState::Fault);
  fault_ = f;
  source_ = RunSource::None;
  phase_ = ProgPhase::None;
  if (prog_life_ != kPlNone) ++prog_serial_;   // R22J142
  prog_life_ = kPlNone;
  last_stop_ = StopReason::Fault;
  stop_epoch_.fetch_add(1, std::memory_order_release);
  beginHold(now);
}
bool Engine::ackFault() {
  if (state_ != RunState::Fault) return false;
  fault_ = Fault::None;
  setState(RunState::Stopped);
  p_bad_ = false;
  return true;                                   // 시작하지 않는다
}
void Engine::completeProgram(uint32_t now) {
  // R22J142 : the natural end keeps REAL feedback on the terminal pressure (the evaluator at t = 1, saturated),
  // clock frozen at the duration, once. Only STOP / Back / leaving the run screen / a fault / protection end it (handleStop / enterFault), and
  // the acknowledgement re-prepares t = 0 (ackProgramDone). No automatic restart, close or open.
  // The documented 정지/완료/오류 epoch still advances at the curve's end (stopEpoch): inputs issued during the curve, the console touch-producer
  // arm and the remote arm end with it as before; the hold itself is the same run, re-bound to the new epoch (a STOP stays pending-checked).
  (void)now;
  phase_ = ProgPhase::Done;
  elapsed_ms_ = prog_dur_ms_;
  target_ = prog_pend_; prog_life_ = kPlEndHold; ++prog_serial_;
  const uint32_t prior=command_epoch_;
  const bool owned=prior==inputEpoch()&&!stop_pending_.load(std::memory_order_seq_cst);
  stop_epoch_.fetch_add(1, std::memory_order_release);
  command_epoch_=prior+1u; // do not absorb a concurrent request-time STOP epoch
  if(owned&&!stop_pending_.load(std::memory_order_seq_cst)&&command_epoch_==inputEpoch()&&act_.controlHandoff(prior,command_epoch_)){
    // Trusted same-operation relabel only. Keep phase, residual, acquired PID
    // memory, lease and any reverse's original absolute deadline unchanged.
    if(act_.hybrid.valid&&act_.hybrid.epoch==prior)act_.hybrid.epoch=command_epoch_;
  }else act_.controlRevoke();
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())act_.controlRevoke();
}
void Engine::endPulse(uint32_t now, bool to_settle) {
  // An endpoint already wrote neutral/detach. Do not extend its delivered
  // rectangle to the later consumer tick or reattach an already stopped pad.
  if(tune_active_){
    if(last_pulse_active_){
      if(PC_CORE_MINIMAL){act_.controlNeutralRetire(command_epoch_,s_.neutral_us);noteOutputRetired(outputNow());}
      else tuneRetireOutput(outputNow());
    }
    return;
  }
  toNeutral();
  now=safe_edge_; // only delivered exposure through the actual software neutral call
  writeSafe(0); // detached observation permits reserved UI updates, not a power-off claim
  move_dir_ = 0;
  last_pulse_active_ = false;
  last_pulse_end_ = now;
  if (to_settle && state_ == RunState::Run) { ctl_ = C_SETTLE; settle_end_ = now + restMs(); }
}
void Engine::finishJog(uint32_t now) {
  stop_epoch_.fetch_add(1, std::memory_order_release);
  toNeutral();
  if (jog_st_.outcome == JogOutcome::Active) {   // R22E: refused before any edge, or delivered move edge -> neutral edge
    jog_st_.t_end = safe_edge_;
    if (jog_st_.t_start) { jog_st_.delivered_ms = elapsedMs(safe_edge_, jog_st_.t_start); jog_st_.outcome = JogOutcome::Done; }
    else jog_st_.outcome = JogOutcome::Refused;
    jog_st_.peak_ma = ep_.peakMa();
  }
  if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; }
  move_dir_ = 0;
  jog_pending_ = false;
  setState(RunState::Stopped);
  source_ = RunSource::None;
  last_stop_ = StopReason::Complete;
  beginHold(now);
}
Engine::MoveDecision Engine::applyPulse(Dir d, uint32_t ms, uint32_t now, bool cached_close) {
  if (s_.pulse_us == 0 || (tune_active_ && ms > kSeekBurstCapMs)) {
    MoveDecision decision;decision.at=outputNow();decision.epoch=command_epoch_;decision.observed_epoch=inputEpoch();decision.mask=kRfDeadline;decision.code=kTdPulseTime;tdRefuse(decision.mask,decision.at);return decision;
  }
  const MoveDecision decision=writeMove(pulseUs(d),now,d==Dir::Open?1:-1,cached_close,ms);
  if(!decision)return decision;
  now=move_edge_;
  if(!PC_CORE_MINIMAL)ep_.onPulseApplied(d);       // 반대쪽 끝점 래치 해제 (자격 있는 방향성 재무장)
  move_dir_ = (d == Dir::Open) ? 1 : -1;
  if (state_ == RunState::Run) ctl_ = C_PULSE;
  pulse_start_ = now;
  pulse_len_ms_ = ms;
  if(tune_active_){
    tune_pressure_cut_=0;tune_pressure_epoch_=command_epoch_;tune_pressure_edge_=now;
    tune_pressure_seq_=p_.seq;tune_pressure_stamp_=p_.t_ms;
  }
  pulse_tripped_ = false;
  last_pulse_dir_ = move_dir_;
  last_pulse_start_ = now;
  last_pulse_end_ = now;
  last_pulse_active_ = true;
  return decision;
}
// ---------------------------------------------------------------- 시작 선결 조건
StartResult Engine::stateGate(bool jog_or_cal) {
  // A fired reverse cutoff still owns output until the detached hold retires it.
  start_why_ = kSwHold;   // R22J: reservations are waitable (the App keeps the accepted request)
  if (qualification_hold_.load()) { refusal_="자격 관찰 태스크 사용 불가"; return StartResult::Busy; }
  if (recovery_hold_.load()) { refusal_="터치 복구 중"; return StartResult::Busy; }
  if (storage_hold_.load()) { refusal_ = "저장 중"; return StartResult::Busy; }
  if (pairing_hold_.load()) { refusal_ = "리모컨 등록 중"; return StartResult::Busy; }
  if (maintenance_.load() || render_hold_.load()) { refusal_ = "업데이트 중"; return StartResult::Busy; }
  start_why_ = kSwRunning;
  switch (state_) {
    case RunState::Fault: start_why_ = kSwFault; refusal_ = "오류 래치됨: 확인(ack) 필요"; return StartResult::FaultLatched;
    case RunState::Run: refusal_ = "이미 실행 중"; return jog_or_cal ? StartResult::NotStopped : StartResult::AlreadyRunning;
    case RunState::Jog: refusal_ = "조그 진행 중"; return StartResult::NotStopped;
    case RunState::Cal: cancelCal(); refusal_ = "보정 중이어서 취소함 (다시 시도)"; return StartResult::Busy;
    case RunState::Stopped: break;
  }
  start_why_ = kSwNone;
  return StartResult::Ok;
}
StartResult Engine::pressureReady(uint32_t now) const {
  float pa;
  if (!p_have_ || !gaugeOf(p_, &pa) || sampleAge(now, p_.t_ms) > kPressureFreshMs) return StartResult::NoPressure;
  if (!zeroOk(p_)) return StartResult::NoZero;
  return StartResult::Ok;
}
StartResult Engine::sensorGate(uint32_t now, bool need_pressure) {
  if (need_pressure) {
    const StartResult pr = pressureReady(now);
    if (pr == StartResult::NoPressure) { start_why_ = kSwSensor; refusal_ = "압력 샘플 없음/오래됨/무효"; return pr; }
    if (pr == StartResult::NoZero) { start_why_ = kSwSensor; refusal_ = "영점 없음 (압력 영점 보정 필요)"; return pr; }
  }
  Fault why;
  if (!motorCurrentReady(now, &why, true)) {
    if (why == Fault::CurrentInvalid && c_have_ && currentQualOf(c_, s_) == CurrentQual::Nominal)
      refusal_ = "전류 환산이 공칭값: ack_current_nominal 확인 또는 전류 영점 필요";
    else refusal_ = "전류 샘플 없음/오래됨/무효";
    start_why_ = kSwSensor;
    return StartResult::NoCurrent;
  }
  if (motion_cur_.ma >= s_.trip_ma) {
    start_why_ = kSwCurrentTrip;
    refusal_ = "필터 전류가 트립 한계 이상: 시작 금지";
    return StartResult::NoCurrent;
  }
  return StartResult::Ok;
}
static bool programUsable(const ProgramData& p, float target_max, StartResult* why) {
  if (!p.valid || !validProgramContent(p,kPressureCeilMmH2O)) { *why = StartResult::NoProgram; return false; }
  for (int i = 0; i < p.count; ++i)
    if (p.pressure[i] > target_max) { *why = StartResult::TargetRange; return false; }
  return true;
}
void Engine::clearDone() { if (phase_ == ProgPhase::Done && state_ != RunState::Run){phase_ = ProgPhase::None;elapsed_ms_=0;} }   // R22J142: never the live end hold
StartResult Engine::startManual(float t, uint32_t now) {
  return startManual(t, now, inputEpoch());
}
StartResult Engine::startManual(float t, uint32_t now, uint32_t epoch) {
  refusal_ = "";
  // R22J: a non-finite target is no request; any finite one is saturated to [0, target ceiling] (requested/effective kept)
  if (!fin(t)) { start_why_ = kSwTarget; refusal_ = "목표 압력 범위 밖"; return StartResult::TargetRange; }
  const float te = clampf(t, 0.0f, s_.target_max_mmh2o);
  // R22J: a Manual request while Manual runs replaces its target (setTarget semantics), as accepted
  if (state_ == RunState::Run && source_ == RunSource::Manual && !tune_active_) {
    if (epoch != inputEpoch() || stop_pending_.load()) { start_why_ = kSwStop; return StartResult::BadState; }
    noteRequest(t, te); setTarget(te); start_why_ = kSwNone; return StartResult::Ok;
  }
  StartResult r = stateGate(false);
  if (r != StartResult::Ok) return r;
  if (!out_en_) { start_why_ = kSwOutput; refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { start_why_ = kSwButton; refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  r = sensorGate(now, true);
  if (r != StartResult::Ok) return r;
  if (hook_) hook_(hook_ctx_, 2); // validation/application STOP race regression seam
  if (epoch != inputEpoch() || stop_pending_.load()) { start_why_ = kSwStop; return StartResult::BadState; }
  noteRequest(t, te); t = te;
  command_epoch_ = epoch;
  setState(RunState::Run); source_ = RunSource::Manual;
  target_ = t; manual_target_ = t;
  phase_ = ProgPhase::None;
  ctl_ = C_WAIT; settle_end_ = now; move_dir_ = 0;
  p_bad_ = false; hold_active_ = false;
  spd_.reset();seg_start_=now;pid_seq_=p_.seq-1;
  // The admitted first sample is new even when uptime is beyond signed half-range.
  // Match its sequence baseline; do not compare a fresh operation to boot-time0.
  spd_evid_t_=p_.t_ms-1u;
  ep_.resetPeak();
  // Only an explicit start can create the native owner. A STOP that raced
  // begin must still revoke before any plan can be published.
  act_.controlBegin(epoch);
  if (stop_pending_.load(std::memory_order_seq_cst)||epoch!=inputEpoch()) {
    act_.controlRevoke();start_why_=kSwStop;return StartResult::BadState;
  }
  return StartResult::Ok;
}
StartResult Engine::startProgram(const ProgramData& p, uint32_t now) {
  return startProgram(p, now, inputEpoch());
}
StartResult Engine::startProgram(const ProgramData& p, uint32_t now, uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)p; (void)now; (void)epoch;
  start_why_ = kSwOneShot; refusal_ = "프로그램 기능 비활성";
  return StartResult::BadState;
#else
  // R22J142: Start of an aligned / re-prepared program (Run, phase Ready, clock 0) begins its clock now, once, on the program it holds (prepared
  // from the same App working copy at alignment; no editor or load can own it while the run is active, and the timing must still match p).
  // The controller continues (its target already is the t = 0 value). The natural-end hold is never started over: acknowledge first.
  if (state_ == RunState::Run && source_ == RunSource::Program && phase_ == ProgPhase::Ready) {
    refusal_ = "";
    if (epoch != inputEpoch() || stop_pending_.load() || command_epoch_ != epoch) { start_why_ = kSwStop; return StartResult::BadState; }
    if (p.meta.duration_ds * 100u != prog_dur_ms_ || p.meta.delay_ds * 100u != prog_delay_ms_) { start_why_ = kSwOneShot; refusal_ = "프로그램이 유효하지 않음"; return StartResult::NoProgram; }
    // the start gates that apply to a running alignment (output, STOP button, fresh sensors, a usable tuple of the selected mode); a failure is
    // REFUSED (kSwOneShot: not queued behind the running alignment, which keeps regulating; the operator may start again)
    if (!out_en_) { start_why_ = kSwOneShot; refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
    if (btn_down_) { start_why_ = kSwOneShot; refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
    { const StartResult g = sensorGate(now, true); if (g != StartResult::Ok) { start_why_ = kSwOneShot; return g; } }
    run_start_ms_ = now; elapsed_ms_ = 0;
    phase_ = prog_delay_ms_ > 0 ? ProgPhase::Delay : ProgPhase::Running; prog_life_ = kPlNone; ++prog_serial_;
    start_why_ = kSwNone; return StartResult::Ok;
  }
  if (state_ == RunState::Run && source_ == RunSource::Program && phase_ == ProgPhase::Done) { start_why_ = kSwOneShot; refusal_ = "종점 압력 유지 중: 확인 먼저"; return StartResult::BadState; }
  return beginProgram(p, now, epoch, true);
#endif
}
StartResult Engine::alignProgram(const ProgramData& p, uint32_t now, uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)p; (void)now; (void)epoch;
  start_why_ = kSwOneShot; refusal_ = "프로그램 기능 비활성";
  return StartResult::BadState;
#else
  return beginProgram(p, now, epoch, false);
#endif
}
bool Engine::ackProgramDone(uint32_t now, uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)now; (void)epoch;
  return false;
#else
  // R22J142 (ack_rearm): the natural-end hold -> t = 0 re-prepared (kPlRearm): the same run keeps regulating, now toward the start value, clock 0;
  // a separate Start is required (no Start even when the start and end values are equal). History is the App's and stays frozen.
  if (state_ != RunState::Run || source_ != RunSource::Program || phase_ != ProgPhase::Done || prog_life_ != kPlEndHold) return false;
  if (epoch != inputEpoch() || stop_pending_.load() || command_epoch_ != epoch) return false;
  phase_ = ProgPhase::Ready; elapsed_ms_ = 0; run_start_ms_ = now; target_ = prog_p0_; prog_life_ = kPlRearm; ++prog_serial_;
  return true;
#endif
}
StartResult Engine::restartProgram(const ProgramData& p, uint32_t now, uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)p; (void)now; (void)epoch;
  start_why_ = kSwOneShot; refusal_ = "프로그램 기능 비활성";
  return StartResult::BadState;
#else
  // NOT CALLED since the remote completion-confirm contract (App::lifecycleStart_locked: a natural-end-hold press is ackProgramDone
  // only). Former behaviour, kept unchanged: START-only remote at the natural-end hold: exactly ackProgramDone (t = 0 re-prepared, same run) followed by the Start of that
  // state (startProgram: the clock once). Every gate of that Start is checked FIRST, so a refusal changes nothing (never an
  // acknowledgement-only result); then the two existing transitions run back to back under the caller's lock. Same run, same
  // controller and output owner: no new operation, epoch, PID reset or dwell.
  refusal_ = "";
  if (state_ != RunState::Run || source_ != RunSource::Program || phase_ != ProgPhase::Done || prog_life_ != kPlEndHold) { start_why_ = kSwOneShot; refusal_ = "종점 유지 상태가 아님"; return StartResult::BadState; }
  if (epoch != inputEpoch() || stop_pending_.load() || command_epoch_ != epoch) { start_why_ = kSwStop; return StartResult::BadState; }
  if (p.meta.duration_ds * 100u != prog_dur_ms_ || p.meta.delay_ds * 100u != prog_delay_ms_) { start_why_ = kSwOneShot; refusal_ = "프로그램이 유효하지 않음"; return StartResult::NoProgram; }
  if (!out_en_) { start_why_ = kSwOneShot; refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { start_why_ = kSwOneShot; refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  { const StartResult g = sensorGate(now, true); if (g != StartResult::Ok) { start_why_ = kSwOneShot; return g; } }
  if (!ackProgramDone(now, epoch)) { start_why_ = kSwOneShot; return StartResult::BadState; }
  return startProgram(p, now, epoch);
#endif
}
StartResult Engine::beginProgram(const ProgramData& p, uint32_t now, uint32_t epoch, bool clock) {
  refusal_ = "";
  StartResult r = stateGate(false);
  if (r != StartResult::Ok) return r;
  if (!out_en_) { start_why_ = kSwOutput; refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { start_why_ = kSwButton; refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  StartResult why = StartResult::Ok;
  // R22J: program points above the target ceiling are saturated to it (requested max / effective kept), not refused
  if (!programUsable(p, 1e30f, &why)) { start_why_ = kSwProgram; refusal_ = "프로그램이 유효하지 않음"; return why; }
  r = sensorGate(now, true);
  if (r != StartResult::Ok) return r;
  if (!prepareProgram(p,prog_)) { start_why_ = kSwProgram; return StartResult::NoProgram; }
  { float pmax = 0; for (int i = 0; i < prog_.count; ++i) { if (prog_.pressure[i] > pmax) pmax = prog_.pressure[i]; if (prog_.pressure[i] > s_.target_max_mmh2o) prog_.pressure[i] = s_.target_max_mmh2o; }
    noteRequest(pmax, pmax > s_.target_max_mmh2o ? s_.target_max_mmh2o : pmax); }
  prog_dur_ms_ = p.meta.duration_ds * 100u;
  prog_delay_ms_ = p.meta.delay_ds * 100u;
  run_start_ms_ = now;
  elapsed_ms_ = 0;
  if (hook_) hook_(hook_ctx_, 2);
  if (epoch != inputEpoch() || stop_pending_.load()) { start_why_ = kSwStop; return StartResult::BadState; }
  command_epoch_ = epoch;
  setState(RunState::Run); source_ = RunSource::Program;
  prog_p0_ = clampf(sampleProgram(prog_, 0.0f), 0.0f, s_.target_max_mmh2o); prog_pend_ = clampf(sampleProgram(prog_, 1.0f), 0.0f, s_.target_max_mmh2o);   // R22J142
  phase_ = !clock ? ProgPhase::Ready : prog_delay_ms_ > 0 ? ProgPhase::Delay : ProgPhase::Running;
  prog_life_ = clock ? (uint8_t)kPlNone : (uint8_t)kPlAlign; ++prog_serial_;
  target_ = clock ? prog_.pressure[0] : prog_p0_;
  ctl_ = C_WAIT; settle_end_ = now; move_dir_ = 0;
  p_bad_ = false; hold_active_ = false;
  spd_.reset();seg_start_=now;pid_seq_=p_.seq-1;
  // The admitted first sample is new even when uptime is beyond signed half-range.
  // Match its sequence baseline; do not compare a fresh operation to boot-time0.
  spd_evid_t_=p_.t_ms-1u;
  ep_.resetPeak();
  // Only an explicit start can create the native owner. A STOP that raced
  // begin must still revoke before any plan can be published.
  act_.controlBegin(epoch);
  if (stop_pending_.load(std::memory_order_seq_cst)||epoch!=inputEpoch()) {
    act_.controlRevoke();start_why_=kSwStop;return StartResult::BadState;
  }
  return StartResult::Ok;
}
SetResult Engine::setTarget(float t) {
  if (!fin(t)) return SetResult::Range;
  t = clampf(t, 0.0f, s_.target_max_mmh2o);
  if (state_ == RunState::Run) {
    if (source_ == RunSource::Program) return SetResult::Busy;
    // A target edit is the same continuous operation. Invalidate only optional
    // reversal evidence tied to the old target, not earned I/D or decision clocks.
    target_ = t;
  }
  manual_target_ = t;
  return SetResult::Ok;
}
StartResult Engine::jog(Dir d, uint16_t ms, uint32_t now) {
  return jog(d, ms, now, inputEpoch());
}
StartResult Engine::jog(Dir d, uint16_t ms, uint32_t now, uint32_t epoch) {
  refusal_ = "";
  StartResult r = stateGate(true);
  if (r != StartResult::Ok) return r;
  if (!out_en_) { refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  if (ms == 0) { refusal_ = "조그 시간 0"; return StartResult::BadState; }
  r = sensorGate(now, false);                      // 압력은 필요 없음, 전류 건강은 필요
  if (r != StartResult::Ok) return r;
  if (ep_.blocked(d)) {
    refused_blocked_++;
    refusal_ = "보호 제한으로 이 방향 차단됨 (반대 방향 구동으로만 해제)";
    return StartResult::BadState;
  }
  uint32_t m = ms;
  if (m > s_.jog_max_ms) m = s_.jog_max_ms;
  if (m > kHardPulseCapMs) m = kHardPulseCapMs;
  if (m == 0) { refusal_ = "jog_max_ms 가 0"; return StartResult::BadState; }
  if (hook_) hook_(hook_ctx_, 2);
  if (epoch != inputEpoch() || stop_pending_.load()) return StartResult::BadState;
  command_epoch_ = epoch;
  setState(RunState::Jog); source_ = RunSource::None;
  jog_dir_ = d; jog_ms_ = m; jog_pending_ = true; hold_active_ = false;
  {const uint32_t id = jog_st_.id + 1; jog_st_ = JogStatus(); jog_st_.id = id;   // R22E: one record per accepted one-shot
   jog_st_.dir = d == Dir::Open ? 1 : -1; jog_st_.req_ms = ms; jog_st_.granted_ms = (uint16_t)m; jog_st_.outcome = JogOutcome::Active;
   float pa = 0; jog_st_.p_start_valid = pressureUsable(now) && gaugeOf(p_, &pa); if (jog_st_.p_start_valid) jog_st_.p_start = pa / kPaPerMmH2O;}
  spd_.reset();pid_seq_=p_.seq-1;
  ep_.resetPeak();
  return StartResult::Ok;
}
// ---------------------------------------------------------------- R12 pressure-goal approach
StartResult Engine::startGoal(Dir d, float t, uint32_t budget_ms, uint32_t now, uint32_t epoch) {
  refusal_ = "";
  StartResult r = stateGate(true);
  if (r != StartResult::Ok) return r;
  if (!out_en_) { refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  if (!fin(t)) { refusal_ = "목표 압력 범위 밖"; return StartResult::TargetRange; }
  t = clampf(t, 0.0f, s_.target_max_mmh2o);   // R22J: saturated to the target ceiling (not refused)
  const uint32_t q = s_.pulse_max_ms < kHardPulseCapMs ? s_.pulse_max_ms : kHardPulseCapMs;
  if (s_.pulse_us == 0 || q < s_.pulse_min_ms) { refusal_ = "펄스 설정으로 구동 불가"; return StartResult::BadState; }
  if (budget_ms < s_.pulse_min_ms) budget_ms = s_.pulse_min_ms;   // R22J: the drive budget is saturated, not refused
  if (budget_ms > kGoalDriveCapMs) budget_ms = kGoalDriveCapMs;
  r = sensorGate(now, true);                       // fresh valid zeroed pressure + fresh qualified current below the trip
  if (r != StartResult::Ok) return r;
  updatePressureDerived(now);
  if (ep_.blocked(d)) {
    refused_blocked_++;
    refusal_ = "보호 제한으로 이 방향 차단됨 (반대 방향 구동으로만 해제)";
    return StartResult::BadState;
  }
  const float v = gauge_mm_;
  const bool there = d == Dir::Close ? v <= t : v >= t;   // R22J: already there = accepted and reached without a drive
  if (hook_) hook_(hook_ctx_, 2);
  if (epoch != inputEpoch() || stop_pending_.load()) return StartResult::BadState;
  if (there) { goal_ = GoalStatus(); goal_.id = ++goal_ids_; goal_.dir = d == Dir::Open ? 1 : -1; goal_.target = t; goal_.start = goal_.last = goal_.best = v;
    goal_.budget_ms = budget_ms; goal_.t0 = goal_.t_end = now; goal_.outcome = GoalOutcome::Reached; return StartResult::Ok; }
  command_epoch_ = epoch;
  setState(RunState::Jog); source_ = RunSource::None;
  jog_pending_ = false; hold_active_ = false; move_dir_ = 0; ctl_ = C_WAIT;
  goal_ = GoalStatus();
  goal_.id = ++goal_ids_; goal_.active = true; goal_.dir = d == Dir::Open ? 1 : -1; goal_.target = t;
  goal_.start = goal_.last = goal_.best = v; goal_.budget_ms = budget_ms; goal_.t0 = now; goal_.outcome = GoalOutcome::Active;
  goal_active_ = true; goal_q_active_ = false; goal_dir_ = d; goal_seq_ = p_.seq;
  goal_post_ = true; goal_gap_start_ = now - kGoalGapMs;   // the admitted start sample is the first evaluation
  goal_len_ms_ = 0; goal_wall_ms_ = 2u * budget_ms + kGoalWallSlackMs;
  ep_.resetPeak();
  return StartResult::Ok;
}
void Engine::goalAccount(uint32_t now) {
  if (!goal_q_active_) return;
  goal_.drive_ms += elapsedMs(now, pulse_start_);
  goal_q_active_ = false;
}
// Every goal end the goal controller decides itself: output to neutral (then the normal hold/detach), no restart, explicit cause.
void Engine::goalEnd(GoalOutcome o, uint32_t now) {
  goalAccount(now);
  if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; move_dir_ = 0; }
  stop_epoch_.fetch_add(1, std::memory_order_release);
  if (servo_us_.load(std::memory_order_relaxed) != 0) { toNeutral(); beginHold(now); } else hold_active_ = false;
  goal_active_ = false; goal_.active = false; goal_.outcome = o; goal_.t_end = now;
  setState(RunState::Stopped); source_ = RunSource::None;
  last_stop_ = StopReason::Goal;
}
void Engine::goalTick(uint32_t now) {
  Fault why;
  // Terminal condition and every guard use fresh measured pressure; without it nothing may be driven.
  if (!pressureUsable(now)) { goalEnd(GoalOutcome::PressureInvalid, now); return; }
  if (!currentHealthy(now, &why, false)) { enterFault(why, now); return; }
  if (elapsedMs(now, goal_.t0) >= goal_wall_ms_) { goalEnd(GoalOutcome::WallTimeout, now); return; }
  if (p_.seq != goal_seq_) {
    goal_seq_ = p_.seq;
    const float v = gauge_mm_;
    goal_.last = v; ++goal_.samples;
    if (goal_dir_ == Dir::Close ? v < goal_.best : v > goal_.best) goal_.best = v;
    if ((int32_t)(p_.t_ms - goal_gap_start_) >= 0) goal_post_ = true;   // stamped after the last quantum ended
    // Evaluated on every fresh sample, also inside an applied quantum: crossing ends the output in this tick.
    if (goal_dir_ == Dir::Close ? v <= goal_.target : v >= goal_.target) { goalEnd(GoalOutcome::Reached, now); return; }
    if (goal_dir_ == Dir::Close ? v >= goal_.start + kGoalAwayMm : v <= goal_.start - kGoalAwayMm) { goalEnd(GoalOutcome::DirectionAway, now); return; }
  }
  if (goal_q_active_) {
    const uint32_t el = elapsedMs(now, pulse_start_);
    if (el >= goal_len_ms_ || el >= kHardPulseCapMs) {
      goalAccount(now);
      endPulse(now, false);                         // neutral, then detached: the quantum's expiry is not completion
      goal_gap_start_ = now; goal_post_ = false;
    }
    return;
  }
  if (ep_.blocked(goal_dir_)) {
    goalEnd(ep_.why(goal_dir_)==kEpProtect?GoalOutcome::CurrentLimit:GoalOutcome::EndpointTrip,now);
    return;
  }
  if (elapsedMs(now, goal_gap_start_) < kGoalGapMs || !goal_post_) return;
  const uint32_t left = goal_.budget_ms > goal_.drive_ms ? goal_.budget_ms - goal_.drive_ms : 0;
  if (left < s_.pulse_min_ms) { goalEnd(GoalOutcome::BudgetExhausted, now); return; }
  if (render_hold_.load()) return;                  // GUI render reservation: no output; the wall watchdog bounds the wait
  const uint32_t q = s_.pulse_max_ms < kHardPulseCapMs ? s_.pulse_max_ms : kHardPulseCapMs;
  const uint32_t len = left < q ? left : q;
  if (applyPulse(goal_dir_, len, now)) { goal_q_active_ = true; goal_len_ms_ = len; ++goal_.quanta; return; }
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch() || render_hold_.load()) return;   // STOP drains next tick
  if (motion_cur_.ma >= s_.trip_ma) { goalEnd(GoalOutcome::CurrentLimit, now); return; }
  goalEnd(GoalOutcome::OutputRefused, now);
}
// ---------------------------------------------------------------- Main113 direct valve operation (Manual screen; see pc_engine.h)
int Engine::directUs(Dir d) const {
  const bool plus = (d == Dir::Open) != s_.invert_dir;   // the existing output-only direction mapping (pulseUs)
  const int off = (int)pressurePwmMax(s_);   // both configured amplitude bounds hold, none raised
  int us = (int)s_.neutral_us + (plus ? off : -off);
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  return us;
}
// Main116: every ordinary direct operation (full Close, full Open, held jogs) publishes directUs: both configured amplitude bounds, in both
// directions. The Main114 Close-only exception (full Close at the HAL end 500 / 2500 us) is removed: it made the commanded Close faster
// than the Open. The HAL maximum now belongs only to the finite endpoint backoff (backoffUs, below).
int Engine::directOnUs(uint8_t kind, Dir d) const {
  (void)kind;
  return directUs(d);
}
bool Engine::filteredTravelReady(Dir d, int on_us) {
  const bool plus = (d == Dir::Open) != s_.invert_dir;
  return s_.pulse_us >= 400 && on_us == (int)s_.neutral_us + (plus ? 400 : -400) &&
    on_us >= 500 && on_us <= 2500 && s_.trip_ma == 1100.0f &&
    currentQualOf(c_, s_) == CurrentQual::Zeroed && escMsValid(s_.esc_ms) &&
    s_.esc_us >= kEscUsMin && s_.esc_us <= kEscUsMax && act_.filteredTravelReady();
}
StartResult Engine::directCheck(Dir d, uint32_t now, uint8_t kind) {
  (void)kind;
  refusal_ = "";
  if (!out_en_) { refusal_ = "출력 비활성 보드 (구동 안 함)"; return StartResult::OutputDisabled; }
  if (btn_down_) { refusal_ = "STOP 버튼이 눌려 있음"; return StartResult::BadState; }
  if (s_.pulse_us == 0 || directUs(d) == (int)s_.neutral_us) { refusal_ = "펄스 설정으로 구동 불가"; return StartResult::BadState; }
  // The ordinary filter is qualified and below threshold before any first edge.
  const StartResult r = sensorGate(now, d == Dir::Open);
  if (r != StartResult::Ok) return r;
  updatePressureDerived(now);
  if (ep_.blocked(d)) {
    refused_blocked_++;
    refusal_ = ep_.why(d) == kEpProtect ? "전류 보호로 이 방향 차단됨 (반대 방향 구동으로만 해제)" : "보호 제한으로 이 방향 차단됨 (반대 방향 구동으로만 해제)";
    return StartResult::BadState;
  }
  return StartResult::Ok;
}
StartResult Engine::startDirect(uint8_t kind, Dir d, uint32_t now, uint32_t epoch) {
  return startDirectOwned(kind, d, now, epoch, false);
}
StartResult Engine::startEndpoint400Once(Dir d, uint32_t now, uint32_t epoch) {
  (void)d; (void)now; (void)epoch;
  refusal_ = "400 us 전용 경로 비활성";
  return StartResult::BadState;
}
StartResult Engine::startDirectOwned(uint8_t kind, Dir d, uint32_t now, uint32_t epoch, bool trial) {
  refusal_ = "";
  if (trial || (kind != kDkTravel && kind != kDkHold)) { refusal_ = "직접 구동 종류 오류"; return StartResult::BadState; }
  StartResult r = stateGate(true);
  if (r != StartResult::Ok) return r;
  r = directCheck(d, now, kind);
  if (r != StartResult::Ok) return r;
  const int on_us = directOnUs(kind, d);
  if (hook_) hook_(hook_ctx_, 2);
  if (epoch != inputEpoch() || stop_pending_.load()) return StartResult::BadState;
  // The operation's native owner first, then the request's STOP/epoch check: a STOP counted before the check refuses here, and a later
  // STOP's revoke lands after this begin (requestStop counts, then revokes), so this begin can never undo it.
  act_.controlBegin(epoch);
  if (epoch != inputEpoch() || stop_pending_.load()) {
    act_.controlRevoke();  // close the aborted native owner if STOP landed during begin
    return StartResult::BadState;
  }
  command_epoch_ = epoch;
  setState(RunState::Jog); source_ = RunSource::None;
  jog_pending_ = false; hold_active_ = false; move_dir_ = 0; ctl_ = C_WAIT;
  const uint32_t id = direct_.id + 1u;
  direct_ = DirectStatus(); direct_.id = id ? id : 1u; direct_.kind = kind; direct_.dir = d == Dir::Open ? 1 : -1;
  fe_trial_ = false; fe_ = FilteredEndpoint(); fe_discontinuity_ = false;
  direct_.filtered_trial = false;
  direct_.outcome = DirectOutcome::Active; direct_.t_req = now;
  direct_.cap_ms = kDirectDriveCapMs;
  direct_.wall_ms = kDirectWallMs;
  direct_.on_us = (uint16_t)on_us; direct_.trips_before = ep_.trips(d); direct_.prot_before = ep_.protects(d);
  sg_ = StartGuard(); direct_prot_kind_ = 0;   // Main115: begun at this operation's first applied edge (directTick)
  { float pa = 0; direct_.p_start_valid = pressureUsable(now) && gaugeOf(p_, &pa); if (direct_.p_start_valid) direct_.p_start = pa / kPaPerMmH2O; }
  direct_on_ = true; direct_release_ = false; direct_lost_ = false; direct_dir_ = d;
  direct_hold_until_ = now + kDirectTouchLeaseMs; direct_obs_t_ = now; direct_lease_ = 0;
  ep_.resetPeak();
  // Main115 MG90 follow-up: this operation replaces the current trace; the conversion in force is recorded with it
  ctrace_.begin(direct_.id, kind, direct_.dir, direct_.on_us, direct_.t_req, currentZeroMv(s_), s_.cur_mv_per_a, s_.cur_divider, s_.trip_ma, s_.cur_zero_acquired);
  return StartResult::Ok;
}
bool Engine::renewDirect(uint32_t id, uint32_t now, uint32_t epoch) {
  if (!direct_on_ || direct_.kind != kDkHold || direct_.id != id || direct_release_ || state_ != RunState::Jog) return false;
  if (epoch != command_epoch_ || epoch != inputEpoch() || stop_pending_.load()) return false;
  if ((int32_t)(now - direct_hold_until_) >= 0) return false;   // an expired touch lease is never revived (TouchLost at the next tick)
  direct_hold_until_ = now + kDirectTouchLeaseMs; ++direct_.touch_renewals;
  return true;
}
bool Engine::endDirect(uint32_t id, uint32_t now, bool lost) {
  if (!direct_on_ || direct_.kind != kDkHold || direct_.id != id || state_ != RunState::Jog) return false;
  // No actuator call here (writes stay in tick/requestStop): no further lease is granted from now, and the next tick ends it.
  if (!direct_release_) direct_lost_ = lost;
  direct_release_ = true; direct_hold_until_ = now;
  return true;
}
uint32_t Engine::directForwardCapMs() const {
  const uint32_t reserve=PC_CORE_MINIMAL?escMsEffective(s_.esc_ms):0;
  return direct_.cap_ms>reserve?direct_.cap_ms-reserve:0;
}
uint32_t Engine::directForwardWallMs() const {
  // Reserve native zero staging and the requested retreat, inside the original wall.
#if PC_CORE_MINIMAL
  const uint32_t reserve=escMsEffective(s_.esc_ms)+kRetreatStageMs;
#else
  const uint32_t reserve=0;
#endif
  return direct_.wall_ms>reserve?direct_.wall_ms-reserve:0;
}
void Engine::directAccount(uint32_t now) {
  if (move_dir_ != 0 && direct_lease_) {
    uint32_t el = elapsedMs(now, direct_obs_t_);
    if (el > direct_lease_) el = direct_lease_;   // the native lease ended the width by itself after this long
    direct_.drive_ms += el; direct_lease_ -= el;
  }
  direct_obs_t_ = now;
}
void Engine::directRecord(DirectOutcome o, uint32_t now) {
  const Dir d = direct_dir_;
  direct_.outcome = o; direct_.t_end = now;
  if (o!=DirectOutcome::Endpoint && o!=DirectOutcome::EscapeFailed &&
      o!=DirectOutcome::HardCurrent && o!=DirectOutcome::StartCurrent) direct_.fully_closed=false;
  const float pk = ep_.peakMa(); if (pk > direct_.peak_ma) direct_.peak_ma = pk;
  float pa = 0; direct_.p_end_valid = pressureUsable(now) && gaugeOf(p_, &pa); if (direct_.p_end_valid) direct_.p_end = pa / kPaPerMmH2O;
  direct_.latched = ep_.blocked(d); direct_.trips_after = ep_.trips(d);
  if(!PC_CORE_MINIMAL)direct_.ran = fe_trial_ ? fe_.running_evidence : sg_.ran();
  if(!PC_CORE_MINIMAL)direct_.over_ms = fe_trial_ ? fe_.over_ms : sg_.overMs();
  if (o != DirectOutcome::Endpoint && o != DirectOutcome::StartCurrent && o != DirectOutcome::HardCurrent && o != DirectOutcome::EscapeFailed) direct_.end_ma = 0;   // v4: a failed escape keeps its raw detection sample
  ctrace_.end((uint8_t)o, (uint8_t)direct_.stop, (uint8_t)direct_.fault, direct_.end_ma, now);   // Main115 MG90 follow-up: post section from here
}
// Main115 MG90 follow-up: one consumed sample into the trace, with the conversion protection applies to it (observation only)
void Engine::ctraceAdd(const CurrentSample& c, bool replay) {
  const CurrentQual q = currentQualOf(c, s_);
  ctrace_.add(c, q != CurrentQual::Invalid, q == CurrentQual::Nominal, q != CurrentQual::Invalid ? currentMa(c.pin_mv, s_) : NAN, replay);
}
// Every end the operation decides itself: native lease retired first, then neutral and the ordinary hold/detach; no restart.
void Engine::directEnd(DirectOutcome o, uint32_t now) {
  directAccount(now);
  const bool ordinary=PC_CORE_MINIMAL&&o==DirectOutcome::Released;
  if(ordinary)act_.controlNeutralRetire(command_epoch_,s_.neutral_us);
  else act_.controlRetire();
  if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; move_dir_ = 0; }
  stop_epoch_.fetch_add(1, std::memory_order_release);   // as finishJog / goalEnd: inputs issued during the operation end with it
  if (PC_CORE_MINIMAL || fe_trial_) { if(ordinary)noteNeutralTail(now);else writeSafe(0);hold_active_=false; }
  else if (servo_us_.load(std::memory_order_relaxed) != 0) { toNeutral(); beginHold(now); } else hold_active_ = false;
  directRecord(o, now);
  fe_trial_.store(false);
  direct_on_ = false; direct_release_ = false; direct_lost_ = false; direct_lease_ = 0;
  ctl_ = C_WAIT; jog_pending_ = false;
  setState(RunState::Stopped); source_ = RunSource::None;
  last_stop_ = StopReason::Complete;
}
void Engine::directTick(uint32_t now) {
  // STOP can arrive during the bounded HAL grant in drainCurrent(), after
  // this tick's STOP dispatch. Do not consume the latch as EscapeFailed first.
  if ((PC_CORE_MINIMAL || filteredTravel()) && (stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())) return;
  Fault why;
  if (!motorCurrentReady(now, &why, false)) { enterFault(why, now); return; }   // as a one-shot jog: no drive on stale/invalid current
  const bool missed_lease=!fe_trial_ && move_dir_ && elapsedMs(now,direct_obs_t_)>=direct_lease_;
  directAccount(now);
  { const float pk = ep_.peakMa(); if (pk > direct_.peak_ma) direct_.peak_ma = pk; }
  const Dir d = direct_dir_;
  const int8_t want = d == Dir::Open ? 1 : -1;
  // a trip of this operation's drive window that arrived after its width had already ended (onTrip saw no active pulse). Main116 v4: such a
  // late sample is latched but starts no escape (v3 rule), so it is no completed endpoint either: EscapeFailed, never Endpoint
  if (ep_.blocked(d)) {
    directEnd(ep_.trips(d) != direct_.trips_before ? DirectOutcome::EscapeFailed :
              ep_.protects(d) != direct_.prot_before ? (direct_prot_kind_ == 2 ? DirectOutcome::HardCurrent : DirectOutcome::StartCurrent) :
              DirectOutcome::Refused, now);
    return;
  }
  if (direct_release_) { directEnd(direct_lost_ ? DirectOutcome::TouchLost : DirectOutcome::Released, now); return; }
  if (direct_.drive_ms >= directForwardCapMs() || elapsedMs(now, direct_.t_req) >= directForwardWallMs()) { directEnd(DirectOutcome::Watchdog, now); return; }
  if (direct_.kind == kDkHold && (int32_t)(now - direct_hold_until_) >= 0) { directEnd(DirectOutcome::TouchLost, now); return; }
  if (d == Dir::Open && !pressureUsable(now)) { directEnd(DirectOutcome::PressureLost, now); return; }
  if (missed_lease) { enterFault(Fault::CurrentStale,now); return; }
  if (hook_) hook_(hook_ctx_, 1);
  if (!gateAcquire()) return;   // a concurrent STOP holds the output gate: it is handled at the next tick
  now = outputNow(); updatePressureDerived(now);
  // every protection again at this final output clock (after the owner-lock wait, the hook and the gate)
  const bool renewal = move_dir_ == want;
  const bool lease_ended = !fe_trial_ && renewal && elapsedMs(now,direct_obs_t_)>=direct_lease_;
  if (renewal && !fe_trial_) directAccount(now); // charge the gate wait to the original selection, not the next lease
  if (lease_ended) {
    gateRelease();
    if (stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch()) return;
    if (direct_.drive_ms>=directForwardCapMs() || elapsedMs(now,direct_.t_req)>=directForwardWallMs())
      directEnd(DirectOutcome::Watchdog,now);
    else if (direct_.kind==kDkHold && (int32_t)(now-direct_hold_until_)>=0)
      directEnd(DirectOutcome::TouchLost,now);
    else if (d==Dir::Open&&!pressureUsable(now)) directEnd(DirectOutcome::PressureLost,now);
    else enterFault(Fault::CurrentStale,now);
    return;
  }
  uint32_t observed = 0; Fault cf = Fault::None;
  const bool live_renewal=PC_CORE_MINIMAL&&renewal&&ordinaryCurrentContinuation(now,want,direct_.on_us);
  uint16_t mask = refuseMask(now, observed, cf, !(live_renewal||(fe_trial_&&renewal)));
  if (renewal) mask &= (uint16_t)~kRfRender;   // an existing drive continues through a GUI render reservation; a new edge waits
  // A live ordinary renewal carries drive through filtered endpoint dwell;
  // a new edge still requires current below the saved threshold.
  if (ep_.blocked(d)) mask |= kRfEndpoint;
  if (d == Dir::Open && !pressureUsable(now)) mask |= kRfPressure;
  if (direct_release_ || (direct_.kind == kDkHold && (int32_t)(now - direct_hold_until_) >= 0)) mask |= kRfDeadline;
  const uint32_t ca = sampleAge(now, c_.t_ms), pa = sampleAge(now, p_.t_ms);
  uint32_t lease = s_.pulse_max_ms < kHardPulseCapMs ? s_.pulse_max_ms : kHardPulseCapMs;
  { const uint32_t l = ca < kCurrentFreshMs ? kCurrentFreshMs - ca : 0; if (l < lease) lease = l; }
  if (d == Dir::Open) { const uint32_t l = pa < kPressureFreshMs ? kPressureFreshMs - pa : 0; if (l < lease) lease = l; }
  if (direct_.kind == kDkHold) { const int32_t l = (int32_t)(direct_hold_until_ - now); if ((uint32_t)(l > 0 ? l : 0) < lease) lease = (uint32_t)(l > 0 ? l : 0); }
  const uint32_t forward_cap=directForwardCapMs(),forward_wall=directForwardWallMs();
  { const uint32_t l = direct_.drive_ms < forward_cap ? forward_cap - direct_.drive_ms : 0; if (l < lease) lease = l; }
  const uint32_t wall_age=elapsedMs(now,direct_.t_req), wall_left=wall_age<forward_wall?forward_wall-wall_age:0;
  if (wall_left < lease) lease=wall_left;
  if (fe_trial_) {
    const uint32_t left=ca<kFeFreshMs?kFeFreshMs-ca:0;
    if (left<lease) lease=left;
  }
  if (!lease) mask |= kRfDeadline;
  const int neutral = (int)s_.neutral_us;
  if (mask) {
    // Nothing is granted: the native lease is retired (revoked on a STOP/epoch change), no directional width remains, and the
    // operation's own ending, if any, is decided at the next tick from the same conditions. A render reservation only waits.
    if (mask & (kRfStop | kRfEpoch)) act_.controlRevoke(); else act_.controlRetire();
    if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; move_dir_ = 0; }
    direct_lease_ = 0;
    const int cur = servo_us_.load(std::memory_order_relaxed);
    if (PC_CORE_MINIMAL || fe_trial_) { if (cur != 0) writeSafe(0); }
    else if (cur != 0 && cur != neutral) toNeutral();
    gateRelease();
    return;
  }
  // one continuous width (on_ms == period_ms: no rest inside the lease), never longer than the lease computed above
  NativePlan plan; plan.epoch = command_epoch_; plan.anchor_ms = now; plan.period_ms = 100; plan.on_ms = 100;
  plan.on_us = fe_trial_ ? direct_.on_us : (int16_t)directOnUs(direct_.kind, d); plan.neutral_us = (int16_t)neutral; plan.lease_ms = (uint16_t)lease; plan.direction = want;
#if PC_CORE_MINIMAL
  // Both direct commands share one native owner and a fixed request wall.
  // Expiry detaches rather than leaving a carrier available to stale work.
  plan.session_ms=wall_left;
  const auto pub=act_.boundedPublish(plan,now);
#else
  if(fe_trial_)plan.session_ms=wall_left;
  const auto pub=fe_trial_?act_.boundedPublish(plan,now):
    act_.normalPublish(plan,now)?BoundedPublish::Applied:BoundedPublish::Refused;
#endif
  bool ok = pub == BoundedPublish::Applied;
  const bool revoked = stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch() || storage_hold_.load() || recovery_hold_.load() ||
                       maintenance_.load() || pairing_hold_.load() || qualification_hold_.load();
  if (revoked) { act_.controlRevoke(); ok = false; }
  if (!revoked && pub == BoundedPublish::Preparing) {
    // No selected edge or stored lease. The next tick must independently
    // qualify current/pressure, original request wall and the same owner.
    servo_us_.store(0, std::memory_order_relaxed);
    gateRelease();
    return;
  }
  if (!ok) {
    if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; move_dir_ = 0; }
    direct_lease_ = 0; servo_us_.store(0, std::memory_order_relaxed);
    gateRelease();
    if (!revoked) directEnd(DirectOutcome::OutputRefused, now);   // the HAL has no finite lease to give: never an unbounded fallback
    return;
  }
  int selected = plan.on_us; uint8_t kind = 1;
  const bool read_selection=act_.normalSelected(&selected, &kind);
  if (fe_trial_ && (!read_selection || kind!=1 || selected!=plan.on_us)) {
    act_.controlRetire(); gateRelease(); directEnd(DirectOutcome::OutputRefused,now); return;
  }
  servo_us_.store(selected, std::memory_order_relaxed);
  const int8_t actual = kind == 1 && selected != 0 && selected != neutral ? (int8_t)(((selected > neutral) != s_.invert_dir) ? 1 : -1) : 0;
  if (actual) {
    if (actual != move_dir_) {   // a new directional edge of this operation: the current window is attributed to it from here
      direct_evidence_=MotionCurrentLpf();
      pulse_tripped_ = false; last_pulse_dir_ = actual; last_pulse_start_ = now; last_pulse_active_ = true; pulse_start_ = now;
      if(!PC_CORE_MINIMAL)ep_.onPulseApplied(d);     // an actually applied width of d releases only the opposite latch (existing rule)
      if (!direct_.t_first) { direct_.t_first = now; ctrace_.firstEdge(now); }
      if (!sg_.begun()) sg_.begin(now);   // Main115: the startup phase starts at the FIRST applied edge only (a later re-edge never renews it)
    }
    direct_lease_ = lease; direct_obs_t_ = now; move_edge_ = now;
  } else {
    if (move_dir_ != 0) { last_pulse_active_ = false; last_pulse_end_ = now; }
    direct_lease_ = 0;
  }
  move_dir_ = actual; ++direct_.renewals;
  gateRelease();
}
#if PC_CORE_MINIMAL
void Engine::coreRetreatBegin(Dir hit,float ma,uint32_t now){
  if(direct_on_){directAccount(now);direct_lease_=0;} // close the forward budget before the retreat
  const bool applied=last_pulse_active_;
  // The mux-guarded qualification already retired forward output.
  noteOutputRetired(now);
  bo_hit_=hit;bo_ctx_=direct_on_?kBcDirect:tune_active_?kBcTune:kBcRun;
  bo_st_=BackoffStatus();bo_st_.ctx=bo_ctx_;bo_st_.hit=hit==Dir::Open?1:-1;
  bo_st_.t_det=now;bo_st_.us=(uint16_t)backoffUs(dirOpp(hit));bo_st_.state=kBoPending;
  bo_wall_=0;
  bo_st_.id=++bo_ids_;if(!bo_st_.id)bo_st_.id=++bo_ids_;
  if(bo_ctx_==kBcRun){bo_st_.i0=spd_.integral();bo_st_.d0=spd_.derivative();}
  bo_pending_=true;bo_active_=false;++bo_serial_;
  ep_.observe(ma);ep_.latchEndpoint(hit);pulse_tripped_=true;ctrace_.verdict(kCvEndpoint);
  if(direct_on_){direct_.end_ma=ma;direct_.fully_closed=direct_.kind==kDkTravel&&hit==Dir::Close;}
  if(tune_active_&&td_.rec&&!td_.finalized){
    td_.trip_kind=1;td_.trip_ma=ma;td_.trip_t=now;td_.trip_dir=bo_st_.hit;
    td_.trip_phase=(uint8_t)tune_.phase;td_.trip_pulse_active=applied;td_.rev++;
  }
}

void Engine::coreRetreatAccount(uint32_t now){
  if(!bo_active_)return;
  const uint32_t span=elapsedMs(now,bo_st_.t0),limit=elapsedMs(bo_wall_,bo_st_.t0);
  bo_st_.delivered_ms=span<limit?span:limit;
  if(bo_ctx_==kBcDirect)direct_.drive_ms+=bo_st_.delivered_ms;
}

void Engine::coreRetreatFinish(uint8_t state,uint8_t why,uint32_t now){
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())return;
  const bool active=bo_active_;
  const auto native=active?act_.tuneExpiry(command_epoch_):TuneExpiry::NotExpired;
  coreRetreatAccount(now);
  if(active){
    bo_st_.native_end=native==TuneExpiry::NativeExpired;
    bo_st_.effective=bo_st_.native_end&&act_.retreatEffective(command_epoch_);
  }
  if(state==kBoCompleted&&!bo_st_.effective){state=kBoInterrupted;why=bo_st_.native_end?kBwNoEffective:kBwNative;}
  // Retirement never remints or revokes the automatic request's native owner.
  // Keep the forward rectangle's end distinct from the reverse's time window.
  const auto forward_end=last_pulse_end_;
  tuneRetireOutput(now);
  last_pulse_end_=forward_end;
  if(bo_ctx_==kBcRun){bo_st_.i1=spd_.integral();bo_st_.d1=spd_.derivative();}
  bo_st_.state=state;bo_st_.why=why;bo_st_.t_end=now;
  bo_active_=bo_pending_=false;
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())return;
  if(state==kBoCompleted)ep_.commitRef(bo_hit_);
  if(direct_on_){
    directEnd(state==kBoCompleted?DirectOutcome::Endpoint:DirectOutcome::EscapeFailed,now);
  }else if(goal_active_)goalEnd(GoalOutcome::EndpointTrip,now);
  else if(state_==RunState::Jog)finishJog(now);
}

void Engine::coreRetreatTick(uint32_t now){
  if(!gateAcquire())return;
  now=outputNow();updatePressureDerived(now);
  uint8_t why=kBwNone;
  const Dir rev=dirOpp(bo_hit_);
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch()){gateRelease();return;}
  if(!act_.nativeOwned(command_epoch_))why=kBwNative;
  else if(qualification_hold_.load()||storage_hold_.load()||recovery_hold_.load()||maintenance_.load()||pairing_hold_.load())why=kBwState;
  if(!why&&bo_active_&&act_.tuneExpiry(command_epoch_)==TuneExpiry::NativeExpired){
    gateRelease();coreRetreatFinish(kBoCompleted,kBwNone,now);return;
  }
  if(!why&&bo_active_&&(int32_t)(now-bo_wall_)>=0)why=kBwNative; // no ISR receipt
  if(!why&&bo_pending_&&elapsedMs(now,bo_st_.t_det)>=kRetreatStageMs)why=kBwDeadline;
  if(why){const auto end=bo_active_?kBoInterrupted:kBoRefused;gateRelease();coreRetreatFinish(end,why,now);return;}
  if(bo_active_||render_hold_.load()){gateRelease();return;}
  uint32_t duration=escMsEffective(s_.esc_ms);
  if(bo_ctx_==kBcDirect){
    const uint32_t age=elapsedMs(now,direct_.t_req);
    const uint32_t left=age<direct_.wall_ms?direct_.wall_ms-age:0;
    const uint32_t drive_left=direct_.drive_ms<direct_.cap_ms?direct_.cap_ms-direct_.drive_ms:0;
    if(duration>left)duration=left;
    if(duration>drive_left)duration=drive_left;
  }
  if(!duration){gateRelease();coreRetreatFinish(kBoRefused,kBwDeadline,now);return;}
  NativePlan plan;plan.epoch=command_epoch_;plan.anchor_ms=now;
  plan.period_ms=plan.on_ms=100;plan.on_us=(int16_t)bo_st_.us;plan.neutral_us=(int16_t)s_.neutral_us;
  plan.direction=rev==Dir::Open?1:-1;plan.lease_ms=(uint16_t)duration;plan.session_ms=duration;
  plan.endpoint_retreat=true;
  const auto pub=act_.boundedPublish(plan,now);
  if(pub==BoundedPublish::Preparing){gateRelease();return;}
  if(pub!=BoundedPublish::Applied){gateRelease();coreRetreatFinish(kBoRefused,kBwNative,now);return;}
  bo_wall_=now+duration;bo_st_.t0=now;bo_st_.ms=duration;bo_st_.state=kBoActive;
  bo_pending_=false;bo_active_=true;
  move_dir_=plan.direction;servo_us_.store(bo_st_.us);
  gateRelease();
}
#endif
// ---------------------------------------------------------------- Main116 endpoint backoff
// Jun (latest): "야 그러면 이렇게 하자. 끝점 도달 시 최대 속도로, 끝점 아닌 방향으로 0.5초 구동, 전류 무시, 그 뒤 끝점으로 설정."
// Only the special 400-us envelope can earn a sampled ordinary endpoint
// and grant a reverse. General current protection cannot grant this phase.
// Once earned: reverse owns output; current samples are telemetry only
//              (processCurrent), on every consumer (no trip, latch, endpoint, protective verdict or second backoff);
//   ends early  STOP / epoch (handleStop: the revoke already cut the pad), output fault, revoked native owner,
//              unusable pressure when reversing toward Open;
//   autonomous  Main116 v3 (owner: "조그 놓아도 끝점으로 기록하기 전에 역방향 움직이는 건 당연한 거 아니야? 밸브는 절대 물리적 끝점에 머무르면 안
//              됨."): once earned, a held jog's release, lost touch or touch lease ends only its ordinary hold (that drive already ended at the
//              endpoint sample); it neither cancels, shortens nor renews the escape, pending or driving; the operation ends after it;
//   context     Main116 v3 (P3): a Manual / Program Run keeps its ordinary calculation going meanwhile (runCalc: Program reference / phase clock,
//              pressure rules, speed-PID decisions with their current-ring antiwindup) and publishes nothing of it;
//   priority    Main116 v4 (owner: "탈출 중에는 화면이나 다른 명령 무시허게 해도 돼. 보호 기능이니 우선적으로 작동해야지."): a GUI paint already
//              in progress finishes its one pass and the escape waits for it with NO timeout (backoffBegin / backoffTick); no new paint starts
//              meanwhile (renderSafe); ordinary operation requests are refused Busy while it is pending or driving (App::valveStart_locked,
//              admit_locked, ackDone_locked: nothing replaced, renewed or queued) and the GUI ignores every touch but STOP (Ui::touchDown);
//              explicit STOP / reset / genuine faults keep their priority over it;
//   width       Main121: neutral_us +- esc_us (settings, 20..1000 us), independent of pulse_us / spd_max_us; it is a commanded width, NOT a
//              measured or guaranteed physical servo speed, and a completed escape does not prove the valve left the stop;
//   completion its time is over (alarm or owner clock): the output is stopped (neutral selected and deadline retired natively, then the
//              software neutral), THEN the hit direction's endpoint reference is committed (EndpointLatch::commitRef), then the consumer's
//              own existing post-endpoint path runs (directEnd(Endpoint) / tripEnd). Interrupted or refused: no reference, and a direct
//              operation ends EscapeFailed (v4), never Endpoint.
// No new start, rearm or latch release comes from the backoff itself: it is not EndpointLatch::onPulseApplied, so the hit latch stays and
// the backoff side is never marked an endpoint. A later ORDINARY opposite drive releases the latch by the existing rule.
// Main121 (Jun: configurable escape speed / time): width = neutral_us +- esc_us in pulseUs's direction / invert mapping, clamped to the HAL
// 500..2500 us exactly as pulseUs does. esc_us 1000 at neutral 1500 is the former fixed HAL end (500 / 2500). A value outside the settings
// range cannot reach here (settingsRangeError); defensively it falls back to the legacy 1000. Zero duration disables output.
int Engine::backoffUs(Dir rev) const {
  const bool plus = (rev == Dir::Open) != s_.invert_dir;
  const int off = (s_.esc_us >= kEscUsMin && s_.esc_us <= kEscUsMax) ? (int)s_.esc_us : (int)kEscUsLegacy;
  int us = (int)s_.neutral_us + (plus ? off : -off);
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  return us;
}
uint32_t Engine::backoffLimitMs(uint32_t now) const {
  uint32_t ms = escMsValid(s_.esc_ms) ? (uint32_t)s_.esc_ms : 0u;
  if (bo_ctx_ == kBcDirect && filteredTravel()) {
    // Fixed end from detection AND the original travel request; waits spend this window.
    const uint32_t det=elapsedMs(bo_st_.t_det,direct_.t_req);
    if (det>=direct_.wall_ms) return 0;
    const uint32_t wall=direct_.wall_ms-det, used=elapsedMs(now,bo_st_.t_det);
    if(wall<ms)ms=wall;
    return used<ms?ms-used:0u;
  } else if (bo_ctx_ == kBcDirect) {
    const uint32_t w = elapsedMs(now, direct_.t_req), wl = w < kDirectWallMs ? kDirectWallMs - w : 0, dl = direct_.drive_ms < kDirectDriveCapMs ? kDirectDriveCapMs - direct_.drive_ms : 0;
    if (wl < ms) ms = wl; if (dl < ms) ms = dl;
  }
  if (bo_ctx_ == kBcGoal) { const uint32_t w = elapsedMs(now, goal_.t0), l = w < goal_wall_ms_ ? goal_wall_ms_ - w : 0; if (l < ms) ms = l; }
  return ms;
}
uint8_t Engine::backoffBegin(Dir hit, uint8_t ctx, uint32_t now) {
  if (bo_active_ || bo_pending_ || !out_en_) return kBbNone;   // never a second, chained or queued backoff
  bo_st_ = BackoffStatus(); bo_st_.id = ++bo_ids_; if (!bo_st_.id) bo_st_.id = bo_ids_ = 1;
  bo_st_.ctx = ctx; bo_st_.hit = hit == Dir::Open ? 1 : -1; bo_st_.t_det = now; bo_st_.us = (uint16_t)backoffUs(dirOpp(hit));
  bo_hit_ = hit; bo_ctx_ = ctx;
  if (ctx == kBcRun) { bo_st_.i0 = spd_.integral(); bo_st_.d0 = spd_.derivative(); }   // P3 observation: the Run's PID at the endpoint sample
  if (ctx == kBcDirect) { directAccount(now); direct_lease_ = 0; }   // the operation's own drive time ends at the endpoint sample
  if (ctx == kBcGoal) goalAccount(now);                             // likewise the goal quantum's
  if (render_hold_.load()) {
    // Main116 v4 (owner: "탈출 중에는 화면이나 다른 명령 무시허게 해도 돼. 보호 기능이니 우선적으로 작동해야지."): a GUI paint already in
    // progress (one Ui::drawAll pass between renderEnter and renderExit, the reservation's existing atomic section) finishes; the escape is
    // RETAINED pending with no timeout and starts at the first control tick after its renderExit (backoffTick). renderSafe() refuses every new
    // paint while the escape is pending or driving, so only that one pass can delay it. The drive into the endpoint ends now (lease retired,
    // neutral): the valve is not pressed into the stop while it waits.
    act_.controlRetire();
    if (ctx == kBcDirect && filteredTravel()) writeSafe(0); else toNeutral();
    move_dir_ = 0; last_pulse_active_ = false; last_pulse_end_ = now;
    bo_pending_ = true; bo_st_.state = kBoPending;
    return kBbOwned;
  }
  return backoffStart(now) ? kBbOwned : kBbRefused;
}
bool Engine::backoffStart(uint32_t now) {
  const Dir rev = dirOpp(bo_hit_);
  const bool trial=bo_ctx_==kBcDirect && filteredTravel();
  uint8_t why = kBwNone;
  if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch()) why = kBwStop;
  else if (qualification_hold_.load() || maintenance_.load() || pairing_hold_.load() || storage_hold_.load() || recovery_hold_.load()) why = kBwState;
  else if (!s_.esc_ms) why = kBwOff;
  else if (rev == Dir::Open && !pressureUsable(now)) why = kBwPressure;
  else if (!act_.endpointBackoffReady()) why = kBwNative;                      // no native deadline: no maximum width (and no owner begin)
  if (!why && !backoffLimitMs(now)) why = kBwDeadline;
  if (why) { backoffClose(kBoRefused, why, now); return false; }
  if (hook_) hook_(hook_ctx_, 1);
  if (!gateAcquire()) { backoffClose(kBoRefused, kBwState, now); return false; }   // a concurrent STOP holds the output gate
  now = outputNow();
  // A one-shot jog, Goal or time-mode drive wrote through servoUs and may have no native owner of this epoch: begin it, then re-check
  // STOP / epoch after the begin (startDirect's order), so a STOP counted before is refused here and a later one revokes this owner.
  if (!act_.nativeOwned(command_epoch_)) {
    if (trial) { gateRelease(); backoffClose(kBoRefused,kBwNative,now); return false; }
    act_.controlBegin(command_epoch_);
    if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_ != inputEpoch()) { act_.controlRevoke(); gateRelease(); backoffClose(kBoRefused, kBwStop, now); return false; }
  }
  {
    now=outputNow();
    uint8_t refusal=kBwNone;
    if (stop_pending_.load(std::memory_order_seq_cst) || command_epoch_!=inputEpoch()) refusal=kBwStop;
    else if (qualification_hold_.load() || maintenance_.load() || pairing_hold_.load() || storage_hold_.load() || recovery_hold_.load()) refusal=kBwState;
    else if (rev==Dir::Open && !pressureUsable(now)) refusal=kBwPressure;
    if (refusal) { gateRelease(); backoffClose(kBoRefused,refusal,now); return false; }
  }
  const uint32_t ms = backoffLimitMs(now);   // at this final output clock
  const int us = backoffUs(rev); const int8_t dir = rev == Dir::Open ? 1 : -1;
  const bool ok = ms && (trial
    ? act_.endpointBackoffBounded(us,dir,(int)s_.neutral_us,command_epoch_,bo_st_.t_det,
                                 backoffLimitMs(bo_st_.t_det),p_.t_ms,rev==Dir::Open?kPressureFreshMs:0u)
    : bo_ctx_==kBcTune ? act_.tuneBackoff(us,dir,ms,(int)s_.neutral_us,command_epoch_)
    : act_.endpointBackoff(us, dir, ms, (int)s_.neutral_us));
  if (!ok) {
    gateRelease();
    backoffClose(kBoRefused, ms ? kBwNative : kBwDeadline, now);   // nothing directional was written (the HAL retired its selection)
    return false;
  }
  servo_us_.store(us, std::memory_order_relaxed); move_edge_ = now;
  qual_.edge(true, now, outputNow()); qual_.event(qMove, now); tdCmd(kEvMove, us, dir, now);   // a Tune's command record accounts it
  // move_dir_ only: it keeps the invalid-sample fault rule and the output supervisor armed while this width is on the pad. The trip
  // bookkeeping of the drive that hit the endpoint (pulse_tripped_, last_pulse_*, pulse_start_) is left exactly as onTrip / directCurrent
  // left it, so every consumer (a Tune leg reads pulse_tripped_ / last_pulse_dir_) sees the existing post-endpoint state after it.
  // Deliberately NOT EndpointLatch::onPulseApplied: this output releases no latch.
  move_dir_ = dir;
  bo_pending_ = false; bo_active_ = true; bo_st_.state = kBoActive; bo_st_.t0 = now; bo_st_.ms = ms;
  gateRelease();
  return true;
}
void Engine::backoffTick(uint32_t now) {
  const bool trial=bo_ctx_==kBcDirect && filteredTravel();
  if (bo_pending_) {
    // Main116 v4 (F1): no render timeout (the former 200 ms refusal is removed: a screen refresh is no reason to leave the valve at the
    // stop). STOP and earlier operation deadlines still have priority; current is not a lease.
    if (!backoffLimitMs(now)) { backoffClose(kBoRefused, s_.esc_ms?kBwDeadline:kBwOff, now); backoffAfter(now); return; }
    if (render_hold_.load()) return;
    if (!backoffStart(now)) backoffAfter(now);
    return;
  }
  // Main116 v3: a held jog's release / lost touch / touch lease is deliberately NOT a reason here (the earned escape is autonomous; the
  // operation ends after it, backoffAfter). A native owner revoked by any path other than STOP / fault / the Manual deadline (all handled
  // before this) has cut the pad: interrupted, never a completed reference.
  if (!act_.nativeOwned(command_epoch_)) { backoffAbort(kBwNative, now); backoffAfter(now); return; }
  if (dirOpp(bo_hit_) == Dir::Open) {
    if (!pressureUsable(now)) { backoffAbort(kBwPressure, now); backoffAfter(now); return; }
    if (trial) act_.endpointBackoffPressure(command_epoch_,p_.t_ms,kPressureFreshMs);
  }
  if (act_.endpointBackoffDue() || (!trial && elapsedMs(now, bo_st_.t0) >= bo_st_.ms)) backoffComplete(now);
}
void Engine::backoffComplete(uint32_t now) {
  const bool trial=bo_ctx_==kBcDirect && filteredTravel();
  act_.endpointBackoffEnd();            // retire any outstanding native deadline
  if (trial) writeSafe(0); else toNeutral();
  now = safe_edge_;
  backoffClose(kBoCompleted, kBwNone, now);
  if (trial) {
    const Dir rev=dirOpp(bo_hit_);
    if (stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch()) {
      backoffClose(kBoInterrupted,kBwStop,now); return; // STOP owns the terminal record
    }
    if (!bo_st_.native_end || (rev==Dir::Open && !pressureUsable(now))) {
      backoffClose(kBoInterrupted,bo_st_.native_end?kBwPressure:kBwNative,now); backoffAfter(now); return;
    }
  }
  move_dir_ = 0; last_pulse_active_ = false; last_pulse_end_ = now;
  ep_.commitRef(bo_hit_);              // THEN the hit direction's endpoint reference: "그 뒤 끝점으로 설정"
  backoffAfter(now);
}
void Engine::backoffAbort(uint8_t why, uint32_t now) {
  if (!bo_active_ && !bo_pending_) return;
#if PC_CORE_MINIMAL
  // STOP/fault already owns terminal operation disposition. Never use the
  // old neutral/re-attach backoff HAL on the shared guarded carrier.
  coreRetreatAccount(now);
  tuneRetireOutput(now);
  bo_st_.state=kBoInterrupted;bo_st_.why=why;bo_st_.t_end=now;
  bo_active_=bo_pending_=false;
  return;
#endif
  const bool was = bo_active_;
  if (was) act_.endpointBackoffEnd();  // after a STOP's revoke the pad is already low; otherwise neutral now
  backoffClose(kBoInterrupted, why, now);
  if (was) { move_dir_ = 0; last_pulse_active_ = false; last_pulse_end_ = now; }
}
void Engine::backoffClose(uint8_t state, uint8_t why, uint32_t now) {
  if (bo_active_) {
    ReverseObs o;
    const bool trial=bo_ctx_==kBcDirect && filteredTravel();
    bo_st_.native_end = act_.reverseObs(&o) && o.native_ended && (!trial || (o.written&&o.completed_pulse_us==bo_st_.us));
    if (trial) {
      if (bo_st_.native_end) {
        bo_st_.completed_pulse_us = o.completed_pulse_us;
        // Native launch-to-alarm span, not one high pulse or time spent in the control task.
        bo_st_.delivered_ms = (o.left_us+500u)/1000u;
      }
    } else if (bo_st_.native_end) {   // ended by the device: the HAL interval from the write's return to the alarm, not this task's wall time
      const uint64_t span = (uint64_t)o.left_us + (o.late_us == 0xFFFFFFFFu ? 0u : o.late_us);
      bo_st_.delivered_ms = (uint32_t)((span + 500u) / 1000u);
    } else bo_st_.delivered_ms = elapsedMs(now, bo_st_.t0); // legacy record
  }
  bo_st_.state = state; bo_st_.why = why; bo_st_.t_end = now;
  if (bo_ctx_ == kBcRun) { bo_st_.i1 = spd_.integral(); bo_st_.d1 = spd_.derivative(); }   // P3 observation: the Run's PID at the end
  bo_active_ = bo_pending_ = false;
}
void Engine::backoffAfter(uint32_t now) {
  // Main116 v4 (F3): only a COMPLETED escape ends a direct operation as Endpoint. A refused / interrupted one ends it as EscapeFailed: the
  // raw latch and trip count of the detection stay (they are the detection evidence), bo.st / bo.why name the failure, no reference.
  // STOP and a fault record Stopped / Fault themselves (handleStop / enterFault) and never come here.
  if (bo_ctx_ == kBcDirect) {
    if ((PC_CORE_MINIMAL || filteredTravel()) && (stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())) return;
    if (direct_on_ && state_ == RunState::Jog) directEnd(bo_st_.state == kBoCompleted ? DirectOutcome::Endpoint : DirectOutcome::EscapeFailed, now);
  }
  else {
    tripEnd(now);                       // the rest (Run settle, jog / goal end) from the output's real end, now
    last_pulse_end_ = bo_st_.t_det;     // but the drive that hit the endpoint ended at its endpoint sample: the backoff is a separate
  }                                     // output, never part of its delivered time (a Tune leg's delivered = last_pulse_end_ - pulse_start_)
}
// ---------------------------------------------------------------- 보정
StartResult Engine::startCal(CalKind k, uint32_t now) {
  return startCal(k, now, inputEpoch());
}
StartResult Engine::startCal(CalKind k, uint32_t now, uint32_t epoch) {
  refusal_ = "";
  if (epoch != inputEpoch() || stop_pending_.load()) return StartResult::BadState;
  StartResult r = stateGate(true);
  if (r != StartResult::Ok) return r;
  if (k != CalKind::PressureZero && k != CalKind::CurrentZero) { refusal_ = "알 수 없는 보정 종류"; return StartResult::BadState; }
  if (hold_active_ || move_dir_ != 0) { refusal_ = "정지 직후: 구동기가 안정될 때까지 대기"; return StartResult::Busy; }
  if (btn_down_) return StartResult::BadState;
  if (hook_) hook_(hook_ctx_, 2);
  if (epoch != inputEpoch() || stop_pending_.load()) return StartResult::BadState;
  if(PC_CORE_MINIMAL&&!detachForService())return StartResult::Busy;
  command_epoch_ = epoch;
  setState(RunState::Cal);
  cal_ = CalStatus();
  cal_.kind = k; cal_.phase = CalPhase::Running; cal_.progress = 0; cal_.total = (uint8_t)kCalSamples;
  cal_.msg = "측정 중";
  cal_res_.epoch=epoch;cal_res_.operation=++cal_serial_;
  cal_start_ = now; cal_n_ = 0; cal_have_seq_ = false; cal_sum_ = 0.0; cal_done_pending_ = false;
  cal_first_ = cal_min_ = cal_max_ = 0.0f;
  if (epoch != inputEpoch() || stop_pending_.load()) { cancelCal(); return StartResult::BadState; }
  return StartResult::Ok;
}
void Engine::cancelCal() {
  if (state_ != RunState::Cal) return;
  cal_.phase = CalPhase::Idle;
  cal_.msg = "취소됨";
  cal_done_pending_ = false;
  setState(RunState::Stopped);
}
void Engine::calAddCurrent(const CurrentSample& c, CurrentQual q) {
  if (q == CurrentQual::Invalid) return;
  if ((int32_t)(c.t_ms - cal_start_) < 0) return;                       // 시작 전 샘플은 신선하지 않다
  if (cal_have_seq_ && (int32_t)(c.seq - cal_last_seq_) <= 0) return;   // 서로 다른(증가하는) seq 만
  if (cal_n_ >= kCalSamples) return;
  const float v = c.pin_mv;
  if (cal_n_ == 0) { cal_first_ = v; cal_min_ = v; cal_max_ = v; cal_sum_ = 0.0; }
  cal_sum_ += (double)(v - cal_first_);
  if (v < cal_min_) cal_min_ = v;
  if (v > cal_max_) cal_max_ = v;
  cal_n_++;
  cal_last_seq_ = c.seq;
  cal_have_seq_ = true;
  cal_.progress = (uint8_t)cal_n_;
}
void Engine::calFinish(bool ok, const char* msg, uint32_t now) {
  (void)now;
  setState(RunState::Stopped);
  cal_.phase = ok ? CalPhase::Done : CalPhase::Failed;
  cal_.msg = msg;
  cal_done_pending_ = ok;
}
void Engine::calTick(uint32_t now) {
  if (cal_.phase != CalPhase::Running) return;
  if (cal_n_ >= kCalSamples) {
    const float spread = cal_max_ - cal_min_;
    const float mean = cal_first_ + (float)(cal_sum_ / (double)cal_n_);
    cal_.spread = spread;
    const float lim = cal_.kind == CalKind::PressureZero ? kCalPressureSpreadPa : kCalCurrentSpreadMv;
    if (!(spread <= lim)) { calFinish(false, "흔들림이 커서 실패 (잠시 후 다시)", now); return; }
    const float value = cal_.kind == CalKind::CurrentZero ? mean * s_.cur_divider : mean;   // 영점은 센서 전압 기준
    cal_.result = value;
    cal_res_.kind = cal_.kind; cal_res_.value = value; cal_res_.spread = spread;
    calFinish(true, "영점 측정 완료", now);
    return;
  }
  if (elapsedMs(now, cal_start_) >= kCalTimeoutMs) calFinish(false, "시간 초과: 유효한 샘플이 부족함", now);
}
bool Engine::takeCalResult(CalResult* out) {
  if (!cal_done_pending_) return false;
  cal_done_pending_ = false;
  if (command_epoch_ != inputEpoch() || stop_pending_.load()) return false;
  if (out) *out = cal_res_;
  return true;
}
// ---------------------------------------------------------------- real bounded autotune
StartResult Engine::startAutotune(float t,uint32_t now,uint32_t epoch){
  uint8_t stage=kTdReqNone;const char* why="";
  const StartResult r=startAutotuneImpl(t,now,epoch,&stage,&why);
  tdRequest(now,t,r,stage,why);
  return r;
}
StartResult Engine::startAutotuneQuiet(float t,uint32_t now,uint32_t epoch){
  uint8_t stage=kTdReqNone;const char* why="";
  const StartResult r=startAutotuneImpl(t,now,epoch,&stage,&why);
  if(r==StartResult::Ok)tdRequest(now,t,r,stage,why);
  return r;
}
StartResult Engine::startAutotuneImpl(float t,uint32_t now,uint32_t epoch,uint8_t* stage,const char** why){
  StartResult r=stateGate(true);if(r!=StartResult::Ok){*stage=kTdReqState;*why=refusal_;return r;}
  if(!out_en_){start_why_=kSwOutput;*stage=kTdReqOutput;*why="output_disabled";return StartResult::OutputDisabled;}
  if(!quietOutput()||hold_active_||btn_down_){start_why_=btn_down_?kSwButton:kSwActuatorRest;*stage=kTdReqServoHold;*why=!quietOutput()?"servo_moving":(hold_active_?"stop_hold":"stop_button");return StartResult::Busy;}
  if(!fin(t)){start_why_=kSwTarget;*stage=kTdReqTarget;*why="target_range";return StartResult::TargetRange;}
  const float t_req=t;t=clampf(t,0.0f,s_.target_max_mmh2o);   // R22J: saturated to the target ceiling (requested kept)
  r=sensorGate(now,true);if(r!=StartResult::Ok){*stage=kTdReqSensor;*why=refusal_;return r;}
  updatePressureDerived(now);
  // Main128 (Jun): no gauge-versus-target start gate: any current pressure is first brought to the requested target by the Tune
  // placement PI (pc_simple_tune.inc SimplePlace), then the search ladder begins. The target is not a safety ceiling.
  if(s_.pulse_min_ms>kSeekBurstCapMs){start_why_=kSwSettings;*stage=kTdReqPulse;*why="pulse_min_gt_drive_cap";return StartResult::BadState;}
  // The single route's first rung is 50 ms and must not be below the configured minimum exposure: refuse before any output
  // (the stored setting is not changed; the runtime carrier check stays at the first rung).
  if(s_.pulse_min_ms>kAlignLadderFirstMs){start_why_=kSwSettings;*stage=kTdReqPulse;*why="pulse_min_gt_first_rung";return StartResult::BadState;}
  if(!tr_){start_why_=kSwTrace;*stage=kTdReqTrace;*why="trace_storage_unavailable";return StartResult::BadState;}
  if(hook_)hook_(hook_ctx_,2);
  if(epoch!=inputEpoch()||stop_pending_.load()){start_why_=kSwStop;*stage=kTdReqEpoch;*why="epoch_or_stop_pending";return StartResult::BadState;}
  start_why_=kSwNone;noteRequest(t_req,t);
  command_epoch_=epoch;tune_=TuneStatus();tune_.origin_epoch=epoch;tune_.result_epoch=epoch+1u;tune_.target=t;target_=t;tune_.requested=t_req;if(t_req!=t)tune_.quality|=kTqSaturated;   // R22J
  // R21A: bind the run to its mode, settings generation and speed context; a later Apply requires the same.
  tune_.generation=s_.generation;tune_.period_ms=s_.spd_period_ms;tune_.max_us=pressurePwmMax(s_);
  tune_hi_us_=pressurePwmMax(s_);tune_off_us_=tune_hi_us_;
  // R22J171: the configured start offsets of this context (the neutral/direction they belong to cannot change while Run; a neutral or
  // direction change clears them in App::applySettings): evidence-less ones (default / assumed 0) are not bound
  tune_cfg_src_=s_.spd_off;for(int k=0;k<2;++k)tune_cfg_off_[k]=offSrc(tune_cfg_src_,k)!=kOsNone?(k?s_.spd.close_us:s_.spd.open_us):0;
  td_rate_=false;hi_close_model_=ProbeModel();first_model_=ProbeModel();   // R22J140: no open model of an earlier run (hiModel/rateSynthLimited, time best effort)
  // R22: a speed-mode run scales every identification level by the measured noise model (pc_rate.h); time mode keeps the
  // accepted legacy gates. The model is (re)measured from each quiet reference window of this run only.
  identify_.setAmplitudeFactor(kStatKq);identify_.setCadence(0);   // R22G: the cadence is set by the quiet reference (speed)
  nm_=NoiseModel();nm_win_.reset();nm_from_=now;nm_refs_=0;rid_=RateIdentDiag();rrow_=RateRow();rate_rows_=0;rate_room_n_=0;
  rate_row_open_=false;rate_room_=false;rate_level_ok_=false;rate_last_dir_=-1;
  rate_acq_=false;rate_acq_force_=false;rate_acq_rst_=0;rate_acq_h_=0;rate_acq_min_=0;rate_hplan_=0;rate_hx_[0]=rate_hx_[1]=0;   // R22C
  for(int k=0;k<2;++k){hi_amp_[k]=hi_tau_[k]=hi_dead_[k]=0;hi_ms_[k]=0;}
  vgReset(&tr_->vg);rate_pair_=RatePair();rrow_pre_=RatePair();rs_prev_c_=0;   // R22B: this run's variogram starts empty
  close_hint_=CloseHint();tune_close_ms_=0;seek_open_settled_=false;
  swing_conflict_[0]=swing_conflict_[1]=false;swing_dir_=-1;seek_goal_cut_=false;
  cold_[0]=ColdWitness();cold_[1]=ColdWitness();swing_cold_=false;
  tune_atm_=p_.atm_valid;tune_zero_=s_.zero_valid;tune_offset_=s_.zero_offset_pa;
  tune_.phase=TunePhase::Baseline;tune_.message="무구동 기준 압력 확인";
  tune_output_mode_.store(true);tune_leased_=false;
  act_.controlBegin(command_epoch_);
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch())act_.controlRevoke();
  const bool idle=PC_CORE_MINIMAL&&neutral_tail_&&act_.controlNeutralPending();
  act_.tuneRetire(command_epoch_);if(!idle)servo_us_.store(0,std::memory_order_relaxed);
  tune_active_=true;tune_start_=tune_phase_start_=now;tune_n_=0;tune_sum_=0;tune_seq_=p_.seq;
  al_t0_=now;al_ladder_=AlignLadderDiag();
  seekWindowReset(now);
  tune_attempt_=0;seek_drive_ms_=0;seek_n_=0;seek_ref_pending_=false;seek_go_=false;td_in_seek_=false;
  seek_cfall_=0;seek_cms_=0;seek_comp_deliv_=0;close_attempt_=0;
  seek_ref_=seek_resp_max_=seek_qual_resp_=seek_qual_gate_=0;
  seek_onset_=false;seek_lat_known_=false;seek_wait_ms_=kSeekSettleMinMs;seek_onset_t_=0;
  // A valid retained model may EXTEND a single finite observation, never prove
  // pressure-unreachability or supply this run's measured flags. Reuse the existing
  // twice-onset waiting rule with its retained deadtime+lag until a real onset is acquired.
  if(validSpeedTuple(s_.spd)&&validSpeedModel(s_.spd)&&
     (s_.spd.model_origin==1||s_.spd.model_origin==3)&&!(s_.spd_q&(kTqMisfit|kTqNoModel|kTqUnsettled))){
    const float wait=ceilf(2000.0f*(s_.spd.dead_s+s_.spd.tau_s));
    if(wait>(float)seek_wait_ms_)seek_wait_ms_=(uint32_t)fminf(wait,(float)kSeekNeutralMaxMs);
  }
  seek_comp_=seek_comp_go_=seek_comp_q_=false;seek_comp_from_=0;seek_net_ms_=seek_leg_ms_=seek_last_deliv_=0;
  seek_region_=seek_room_=seek_lvl_on_=seek_ev_=false;seek_open_n_=0;seek_lvl_=seek_foot_=0;seek_slo_ms_=seek_shi_ms_=seek_ans_ms_=0;
  seek_best_resp_=seek_qual_from_=seek_loss_lvl_=seek_reent_lvl_=0;seek_best_ms_=seek_qual_ms_=0;seek_loss_n_=0;seek_reent_=seek_reclimb_=false;   // R22E
  pg_have322_[0]=pg_have322_[1]=false;pg_answered322_[0]=pg_answered322_[1]=false;pg_ms_[0]=pg_ms_[1]=0;pg_lo_[0]=pg_lo_[1]=pg_hi_[0]=pg_hi_[1]=0;lr322_=0;open_end322_=false;room_given_up322_=false;rate_room_prev322_=0;rate_retry_u322_[0]=rate_retry_u322_[1]=rate_retry_ms322_[0]=rate_retry_ms322_[1]=0;   // R322
  // R13: the planned exposure is no longer capped by pulse_max_ms (the PID Run output ceiling) but by the protective kSeekBurstCapMs.
  tune_min_=tune_max_=gauge_mm_;tune_pulse_ms_=tuneMinMs();
  seek_close_ms_=tune_pulse_ms_;
  setState(RunState::Run);source_=RunSource::None;phase_=ProgPhase::None;ctl_=C_WAIT;move_dir_=0;hold_active_=false;
  tdBegin(now,t);
  td_.al=TdAlign();td_.al.target=t;td_.al.tol=kAlignTolMm;td_.al.start=gauge_mm_;
  tdEnter(now);
  td_.spd.cfg_off[0]=tune_cfg_off_[0];td_.spd.cfg_off[1]=tune_cfg_off_[1];td_.spd.cfg_src=tune_cfg_src_;   // R22J171 evidence
  simple_=SimpleTune();
  // The one reachable Auto Tune route: quiet initial noise -> placement PI to the requested level -> fresh quiet
  // reference -> 50 ms rung doubling with alternating excitation -> repeats/fit -> unsaved Review (pc_simple_tune.inc).
  // Fresh Tune owns no previous rectangle. Keep the native direction latch
  // (checked for each needed direction); clear only the per-pulse result.
  pulse_tripped_=false;
  td_in_seek_=true;
  simpleStage(SimpleInitial,now,TunePhase::Baseline,"무구동: 초기 압력 노이즈 측정");
  *stage=kTdReqOk;
  return StartResult::Ok;
}
// R22J142 : the LIMITED quality bits live in pc_types.h (kTqMisfit / kTqUnsettled / kTqOffsetAssumed / kTqDirUnmeasured). One static
// message per result, the most specific measured cause first; every cause stays in the quality bits (Console, host).
// R22J171: an explicit Apply saves a LIMITED candidate (warning kept), so the suffix no longer says provisional; a reused configured start
// offset is named after the more specific measured causes (it is not a cause by itself).
static const char* limitedMessage(uint16_t q){
  if(q&kTqMisfit)return "제한 모델: 응답 모델 불일치 (경고) - 검토 후 적용";
  if(q&kTqUnsettled)return "제한 모델: 기준 압력 흔들림 (경고) - 검토 후 적용";
  if(q&kTqDirUnmeasured)return "제한 모델: 한 방향 응답 미측정 (경고) - 검토 후 적용";
  if(q&kTqOffsetAssumed)return "제한 모델: 시작 오프셋 미측정 (경고) - 검토 후 적용";
  if(q&kTqOffsetReused)return "제한 모델: 식별 불완전, 저장된 시작 오프셋 사용 (경고) - 검토 후 적용";
  return "제한 모델: 식별 불완전 (경고) - 검토 후 적용";
}
// R22J142 : the UNVALIDATED model of a probe whose lag search completed (fit lvl >= 6: amplitude above the gate, stable tail, crossings,
// lag/delay in range) but failed a model-quality check (rms / unresolved fast lag / late-window consistency / PID range): gain = amp / pulse and
// the measured delay; an unresolved fast lag (indistinguishable from the identifier's sub-grid null family) is bounded by the fit's own mean row
// spacing t_last / (n - 1) (the shortest lag its admitted rows can represent), never by a floor chosen to pass validation. valid = false.
void Engine::finishTune(bool success,const char* message,uint32_t now,uint8_t code){
  // R22J: a speed-mode identification that ends for a model-quality or convenience reason still returns its best measured result
  // (complete, LIMITED, or an explicit no-model outcome with the reason as a warning); protection endings are unchanged.
  const bool protective=code==kTdTrip||code==kTdPressure||code==kTdFault||code==kTdPulseTime||code==kTdBadState||code==kTdPressureLimit;
  // Main128: a failed target alignment measured nothing (identification never began): no best-effort/LIMITED candidate, so App has
  // nothing to autosave and the saved record stays exactly what the start's own guarded pre-probe record left (Failed, persistence 0).
  const bool aligning=code==kTdAlign;
  const bool skip_best=tune_skip_best_;tune_skip_best_=false;   // R21: a refused low-confidence derivation stays Failed (no guard bypass)
  if(!success&&!protective&&!aligning&&!skip_best&&tune_active_&&tuneBestEffort(code,message,now)){success=true;message=limitedMessage(tune_.quality);}
  if(rp_.active)rateEndPend(8,now);   // R22H: the run ended while a plan waited (it is never launched afterwards)
  // R322 (d): the run's metadata: a success that is LIMITED keeps its REAL ending (best effort: the converted code; rateSynth: kTdLimited)
  meta322Fill(success?((tune_.limited||(tune_.quality&kTqLimited))?code:(uint8_t)kTdOk):code);
  tdFinish(code,message,success,now);
  tune_active_=false;handleStop(StopReason::Calibration,now,!protective);
  if(!neutral_tail_&&servo_us_.load()!=0){toNeutral();writeSafe(0);}hold_active_=false;
  tune_off_us_=0;td_rate_=false;rate_row_open_=false;
  // Explicit-save contract: natural completion enters Review in RAM (persistence=0)
  // and NEVER triggers automatic persistence. Only explicit user Save persists valid new gains.
  tune_.phase=(protective)?TunePhase::Cancelled:(success?TunePhase::Review:TunePhase::Failed);tune_.message=message;
  tune_.persistence=0;
  if(!success||protective){tune_.spd_candidate=SpeedConfig();tune_.coeff_src=kMsNone;}
}
static void tdSat16(uint16_t* v) { if (*v < 0xFFFFu) ++*v; }
static void tdSat8(uint8_t* v) { if (*v < 0xFFu) ++*v; }
// ---------------------------------------------------------------- R22 measured statistics (speed-mode run)
uint32_t Engine::tuneMinMs() const{
  // Leave a complete carrier after a possible one-period duty update.
  // No HAL observer on a host adapter: retain its configured minimum.
  const uint32_t hz=out_have_&&out_last_.cfg_ok?out_last_.timer_hz:0;
  const uint32_t carrier=hz?(2000u+hz-1u)/hz:0;
  return carrier>s_.pulse_min_ms?carrier:s_.pulse_min_ms;
}
// Sample-time witness for the current successful native publication, not
// the mutable latest control snapshot. Once crossed, a later sample cannot
// undo it. No output action during App drain; STOP and native expiry win.
void Engine::tunePressureSample(const PressureSample& p,uint32_t now){
  if(!tune_active_||!tune_leased_||!last_pulse_active_||!move_dir_||pulse_tripped_||
     tune_pressure_epoch_!=command_epoch_||command_epoch_!=inputEpoch()||stop_pending_.load()||
     tune_pressure_edge_!=pulse_start_||(int32_t)(p.t_ms-pulse_start_)<=0||
     (int32_t)(p.t_ms-tune_lease_end_)>=0||(int32_t)(now-p.t_ms)<0||
     sampleAge(now,p.t_ms)>kPressureFreshMs||(int32_t)(p.seq-tune_pressure_seq_)<=0||
     (int32_t)(p.t_ms-tune_pressure_stamp_)<=0)return;
  tune_pressure_seq_=p.seq;tune_pressure_stamp_=p.t_ms;
  float pa;
  if(p.atm_valid!=tune_atm_||s_.zero_valid!=tune_zero_||s_.zero_offset_pa!=tune_offset_||!zeroOk(p)||!gaugeOf(p,&pa))return;
  const float v=pa/kPaPerMmH2O;
  uint8_t hit=0;
  if(simple_.stage==SimplePlace){
    if(move_dir_>0?v>=tune_.target-(simple_.tol-simple_.place_guard):v<=tune_.target+(simple_.tol-simple_.place_guard))hit=kPeLevel;
  }else if(simple_.stage==SimpleSearchDrive||simple_.stage==SimpleFitDrive){
    if(move_dir_>0&&v>=s_.target_max_mmh2o)hit=kPeTarget;
    if(move_dir_<0&&v<=0)hit=kPeFloor;
  }else switch(tune_.phase){
    case TunePhase::SeekBurst:
      if(seek_lvl_on_&&(seek_comp_?v<=seek_lvl_:v>=seek_lvl_)){
        hit=kPeLevel;
        if(!seek_comp_&&v>=tune_.target)hit|=kPeTarget;
        if(seek_comp_&&seek_lvl_==0)hit|=kPeFloor; // the existing cold Close floor, not a new global limit
      }
      break;
    case TunePhase::OpenPulse:
      if(move_dir_>0&&v>=tune_.target)hit=kPeTarget;
      break;
    case TunePhase::RatePulse:
      if(rate_dir_==0&&v>=tune_.target)hit|=kPeTarget;
      if(rate_room_&&(rate_dir_==0?v>=rate_room_lvl_:v<=rate_room_lvl_))hit|=kPeLevel;
      break;
    default:break; // Close identification had no in-pulse level comparator
  }
  if(hit){tune_pressure_phase_=tune_.phase;tune_pressure_cut_|=hit;}
}
uint8_t Engine::tunePressureCut() const{
  return tune_active_&&!pulse_tripped_&&!stop_pending_.load()&&tune_pressure_epoch_==command_epoch_&&
    command_epoch_==inputEpoch()&&tune_pressure_edge_==pulse_start_&&tune_pressure_phase_==tune_.phase?tune_pressure_cut_:0;
}
uint8_t Engine::takeTunePressureCut(){
  const uint8_t hit=tunePressureCut();tune_pressure_cut_=0;return hit;
}
void Engine::pressureObservationLost(){
  if(tune_active_&&simple_.stage!=SimpleOff)simple_.pressure_bad=true;
  if(tune_active_&&swing_dir_>=0)swing_valid_=false;
}
void Engine::tuneSwingSample(const PressureSample& p,uint32_t now){
  if(!tune_active_||swing_dir_<0)return;
  const bool post=(int32_t)(p.t_ms-swing_edge_)>0;
  const int32_t dt=(int32_t)(p.t_ms-swing_stamp_);
  if(!post){
    // A late acquisition from before the pulse is never response evidence.
    if((int32_t)(swing_stamp_-swing_edge_)>0)swing_valid_=false;
    else if(dt>0&&p.seq==swing_seq_+1){swing_seq_=p.seq;swing_stamp_=p.t_ms;}
    return;
  }
  float pa=0;
  if(dt<=0||p.seq!=swing_seq_+1||dt>(int32_t)kPressureFreshMs||
     (int32_t)(now-p.t_ms)<0||p.atm_valid!=tune_atm_||!zeroOk(p)||!gaugeOf(p,&pa)){
    swing_valid_=false;return;
  }
  swing_seq_=p.seq;swing_stamp_=p.t_ms;
  swing_peak_=fmaxf(swing_peak_,(swing_dir_==0?1.0f:-1.0f)*(pa/kPaPerMmH2O-swing_from_));
}

// R8: the open identification probe is launched from Baseline (attempt 1: the legacy fixed probe) and from Rebaseline
// (attempts 2..3: a probe whose length was qualified by exploration). Exploration itself is never fed to the identifier.
bool Engine::tuneOpenReady(uint32_t now) const{
  float pa=0;
  return pressureUsable(now) && gaugeOf(p_,&pa) && pa/kPaPerMmH2O<tune_.target;
}
void Engine::seekWindowReset(uint32_t now){seek_wn_=0;seek_wsum_=0;seek_wmin_=seek_wmax_=0;seek_wstart_=now;seek_prev_ok_=false;seek_prev_mean_=0;seek_whave_=false;seek_wlast_=0;seek_wgap_=0;seek_wbad_=false;seek_wclosed_=false;seek_wcov_=false;seek_wmean_=0;}
bool Engine::tuneContext() const{
  return command_epoch_==inputEpoch() && tune_atm_==p_.atm_valid &&
    tune_zero_==s_.zero_valid && tune_offset_==s_.zero_offset_pa;
}
// The 50 ms ladder rung is defined on a read-back 50 Hz carrier and must not be below the native effective minimum there.
bool Engine::alignLadderCarrier() const{
  // The 50 ms rung is defined on a read-back 50 Hz carrier and must not be below the native effective minimum there.
  return out_have_&&out_last_.cfg_ok&&out_last_.timer_hz==50&&tuneMinMs()<=kAlignLadderFirstMs;
}
#include "pc_simple_tune.inc"
void Engine::tuneTick(uint32_t now){
  if(!tuneContext()){finishTune(false,"식별 중 압력 기준 변경",now,kTdPressure);return;}
  Fault why;
  if(!pressureUsable(now)){finishTune(false,"압력 무효 또는 오래됨",now,kTdPressure);return;}
  if(!currentHealthy(now,&why,true)){enterFault(why,now);return;}
  simpleTick(now);   // the single Auto Tune route (pc_simple_tune.inc); there is no other Tune state machine
}
// ---------------------------------------------------------------- R22 measured rate stage (speed mode)
// After both high-amplitude fits (lag/delay), each direction's speed curve is measured with single rectangles at chosen
// PWM offsets. One rectangle yields: the sustained rate r = in-drive slope (fresh samples from delay + ONE lag constant
// after the edge to delay after neutral; the lag tail is modelled explicitly) minus the pre-drive pair's slope, the settled
// response A (the settled window pairs before and after, rateSettleN samples each at the measured cadence), and the start
// jump J = A - r T. A rectangle is classified disturbed (R22B: drift change across it) / reverse / not steady / moving /
// stalled against t x its measured SE; offsets are bisected between the largest stalled and smallest moving amplitude. Durations come
// from the measured lag, noise and reference rate; room from measured upper-bound responses; every drive still passes
// the unchanged output gate, endpoint/current/pressure/STOP protections and kSeekBurstCapMs/kSeekDriveCapMs/kSeekBurstCap.
static uint16_t rateSettleN(const NoiseModel& m){
  // a settle window carries at least kStatMinDf+2 effectively independent samples at the measured inflation (R22B: the
  // empirical long-run inflation of the run's variogram); a settle pair (two windows) fits the bounded variogram buffer.
  const float n=ceilf((kStatMinDf+2)*fmaxf(1.0f,m.vg?m.infl_lr:m.infl));
  return (uint16_t)(n<3?3:(n>kVgBuf/2?kVgBuf/2:n));
}
uint32_t Engine::rateTailMs(int d,float up) const{
  // the post-drive wait of ratePulseTick (delay + k lag constants, k = max(3, ln(A_up / SE_level))) plus one settled pair
  const float sel=sqrtf(nm_.varMean(rateSettleN(nm_)));
  const float kk=fmaxf(3.0f,logf(fmaxf(isfinite(up)?up:0,1e-3f)/fmaxf(sel,1e-6f)));
  return (uint32_t)ceilf(1000.0f*(hi_dead_[d]+kk*hi_tau_[d]))+(uint32_t)ceilf(2000.0f*rateSettleN(nm_)/fmaxf(nm_.hz,1e-3f));
}
// R22C: lower bound of the quiet extent still to observe for horizon H: twice the horizon plus one lag class (so a class
// estimate at or beyond H lies inside the half-extent support); none when the committed support already reaches H.
uint32_t Engine::rateAcqMs(uint16_t H) const{
  if(!(nm_.hz>0))return 0;
  if(nm_.vg&&nm_.sup>=H)return 0;
  return (uint32_t)ceilf(1000.0f*2.0f*(float)(H+(H>256?16:8))/nm_.hz);
}
// R22J: the measured high-amplitude rectangle of direction d: rate (mm/s at tune_hi_us_), lag, delay (rate stage: hi_*; before it,
// the fitted probe models). False when that probe was never fitted.
bool Engine::hiModel(int d,float* rate,float* tau,float* dead) const{
  if(hi_ms_[d]==0)return false;
  const ProbeModel& m=d==0?first_model_:hi_close_model_;
  const float g=hi_amp_[d]>0?hi_amp_[d]/(float)hi_ms_[d]:(m.valid?m.gain:0);
  const float ta=hi_tau_[d]>0?hi_tau_[d]:m.tau_s,de=hi_amp_[d]>0?hi_dead_[d]:m.dead_s;
  if(!(g>0)||!isfinite(g)||!(ta>0)||!isfinite(ta)||!(de>=0)||!isfinite(de))return false;
  *rate=g*1000.0f;*tau=ta;*dead=de;return true;
}
// R22J LIMITED speed tuple from what this run measured, every assumption explicit (docs/R22J-COMMAND-EXECUTION.md 4):
//  per direction, >= 2 moving rate rows: the least-squares line r = k (u - u0) of those rows (no linearity / dof test);
//  1 moving row: k = r / (u - u_stall) through the largest measured stalled amplitude (0 if none) -> start offset u_stall;
//  no moving row: the high-amplitude probe's mean rate over its offset, k = r_hi / u_hi, start offset 0.
// gain = the largest direction slope (as the complete synthesis), lag/delay = the largest measured, SIMC unchanged. Flagged LIMITED:
// a single-point slope overstates the gain margin it cannot measure (R22J171: saved only by an explicit Apply, its quality bits kept).
// R22J142 : per direction the result says what was measured: *q |= kTqOffsetAssumed when a start offset has no measurement basis (no
// two-row line and no measured stalled amplitude: 0 is used), kTqDirUnmeasured when a direction has no measured response (no slope of its own).
// R22J171: in exactly that no-basis case a usable configured start offset u_c of the run's context (cfgOffset) replaces the assumed 0: the
// one-row and probe rules take u_c as their start-offset basis (k = r / (u - u_c), start offset u_c) and an unmeasured direction keeps u_c;
// *q |= kTqOffsetReused instead of kTqOffsetAssumed. A start offset this run measured (line, stalled amplitude) always takes precedence.
// *off = OffsetSrc per direction (measured / configured / none).
bool Engine::cfgOffset(int k,float umin,bool hm,uint16_t* u) const{
  // configured evidence bound at the run start, inside the run's output range (as settingsInRange), and consistent with this run's own
  // measurements: strictly below the smallest amplitude measured as moving and below the moving high-amplitude probe
  if(offSrc(tune_cfg_src_,k)==kOsNone)return false;
  const uint16_t v=tune_cfg_off_[k];
  if(v>400||(uint32_t)v+s_.spd_min_us>pressurePwmMax(s_)||!((float)v<umin)||(hm&&v>=tune_hi_us_))return false;
  *u=v;return true;
}
bool Engine::rateSynthLimited(SpeedConfig* out,uint16_t* q,uint8_t* off){
  // R22J171: a tuple built on a reused configured offset that the unchanged SIMC/range check refuses is never the only outcome: the same
  // rule is evaluated once more without reuse (the R22J142 result, offsets assumed 0 and flagged), so a configured value can only add a result
  for(int pass=0;pass<2;++pass){
  const bool allow=pass==0;bool reused=false;
  SpeedConfig c;c.gain=0;float tau=0,dead=0;uint16_t st0[2]={0,0};bool any=false;uint16_t qq=0;uint8_t os[2]={kOsNone,kOsNone};
  for(int k=0;k<2;++k){
    float rh=0,ta=0,de=0;const bool hm=hiModel(k,&rh,&ta,&de);if(hm){tau=fmaxf(tau,ta);dead=fmaxf(dead,de);}
    const RateDir& d=rid_.d[k];float sw=0,su=0,sr=0,suu=0,sur=0;int n=0;uint16_t ub=0;float rb=0;
    for(int i=0;i<d.n;++i){const RateAmp& a=d.amp[i];if(a.cls!=kRcMove||!(a.r>0)||!isfinite(a.r))continue;
      sw+=1;su+=a.u;sr+=a.r;suu+=(float)a.u*a.u;sur+=(float)a.u*a.r;++n;if(a.u>ub){ub=a.u;rb=a.r;}}
    float kk=0,u0=0;
    if(n>=2){const float mu=su/sw,mr=sr/sw,Suu=suu-sw*mu*mu,Sur=sur-sw*mu*mr;if(Suu>0&&Sur>0){kk=Sur/Suu;u0=mu-mr/kk;}}
    const bool line=kk>0;
    float umin=1e9f;for(int i=0;i<d.n;++i)if(d.amp[i].cls==kRcMove&&d.amp[i].u<umin)umin=d.amp[i].u;
    uint16_t uc=0;const bool reuse=allow&&!line&&d.u_stall==0&&cfgOffset(k,umin,hm,&uc);   // R22J171: no start offset measured by this run
    reused=reused||reuse;
    const uint16_t b1=reuse?uc:d.u_stall,bh=reuse?uc:0;
    if(!(kk>0)&&n>=1&&ub>b1){kk=rb/(float)(ub-b1);u0=(float)b1;}
    if(!(kk>0)&&hm&&tune_hi_us_>bh){kk=rh/(float)(tune_hi_us_-bh);u0=(float)bh;}
    if(!(kk>0)||!isfinite(kk)){qq|=kTqDirUnmeasured|(reuse?kTqOffsetReused:kTqOffsetAssumed);if(reuse){st0[k]=uc;os[k]=kOsConfigured;}continue;}
    if(!line&&d.u_stall==0)qq|=reuse?kTqOffsetReused:kTqOffsetAssumed;
    os[k]=line||d.u_stall>0?kOsMeasured:(reuse?kOsConfigured:kOsNone);
    if(u0<(float)d.u_stall)u0=(float)d.u_stall;
    if(u0>umin-1)u0=umin-1;
    if(!(u0>=0))u0=0;
    st0[k]=(uint16_t)floorf(u0);c.gain=fmaxf(c.gain,kk);any=true;
  }
  if(!any||!(tau>0))return false;
  c.tau_s=tau;c.dead_s=dead;c.open_us=st0[0];c.close_us=st0[1];c.model_origin=2; // LIMITED construction never validates a complete plant model
  if(!synthesizeSpeedPid(c,tune_.period_ms,s_.response_ratio)||c.open_us+s_.spd_min_us>pressurePwmMax(s_)||c.close_us+s_.spd_min_us>pressurePwmMax(s_)){if(reused)continue;return false;}
  *out=c;if(q)*q|=qq;if(off)*off=offPack(os[0],os[1]);return true;
  }
  return false;
}
// R22J: a speed-mode run that ends for a model-quality or convenience reason (codes below) returns its best measured result.
// Protection endings (pressure invalid/reference, fault, trip, output-gate refusal, pulse-time mismatch, internal state, STOP,
// the pressure limit) are NOT converted. Returns false to let finishTune record the ending unchanged.
// ---- R322: speed-mode identification without Tune-wide elapsed / attempt-count / cumulative-exposure endings -------------------
// R322 (d): TuneStatus::meta322 from what THIS run measured (never from legacy kTq / direction guesses) and its collected causes.
void Engine::meta322Fill(uint8_t code){
  ModelMeta322 M;M.end=code;M.quality=tune_.quality;
  uint16_t mb=0;
  if(nm_.valid)mb|=kMbNoise;
  const bool om=first_model_.valid&&first_model_.gain>0&&isfinite(first_model_.gain)&&first_model_.tau_s>0;
  const bool cm=hi_close_model_.valid&&hi_close_model_.gain>0&&isfinite(hi_close_model_.gain)&&hi_close_model_.tau_s>0;
  if(om)mb|=kMbOpenTau|kMbOpenDead;
  if(cm)mb|=kMbCloseTau|kMbCloseDead;
  {
    for(int k=0;k<2;++k){
      bool mv=false;const RateDir& d=rid_.d[k];
      for(int i=0;i<d.n&&i<kRateMaxAmps;++i)if(d.amp[i].cls==kRcMove&&d.amp[i].r>0&&isfinite(d.amp[i].r))mv=true;
      if(mv)mb|=k==0?(kMbRateOpen|kMbOpenGain):(kMbRateClose|kMbCloseGain);
      else if(k==0?om:cm)mb|=k==0?kMbOpenGain:kMbCloseGain;   // the gain of that direction from its own fitted probe response
      if(tune_.coeff_src!=kMsRetained&&validSpeedTuple(tune_.spd_candidate)&&offSrc(tune_.off_src,k)==kOsMeasured)mb|=k==0?kMbOpenOffset:kMbCloseOffset;
    }
  }
  M.meas=mb;
  uint16_t lr=lr322_;
  const bool complete=(code==kTdOk)&&!tune_.limited&&!(tune_.quality&kTqLimited);
  if(!complete){
    // a speed tuple's gain is the rate slope: a direction without measured rate rows is unmeasured for the LIMITED cause
    if(!(mb&(kMbRateOpen)))lr|=kLrOpenUnmeasured;
    if(!(mb&(kMbRateClose)))lr|=kLrCloseUnmeasured;
    if((tune_.quality&kTqMisfit)||(first_model_.gain>0&&!first_model_.valid)||(hi_close_model_.gain>0&&!hi_close_model_.valid))lr|=kLrMisfit;
    if((tune_.quality&kTqUnsettled)||code==kTdBaseline||code==kTdUnsettled)lr|=kLrUnsettled;
    if(tune_.quality&kTqOffsetReused)lr|=kLrOffsetReused;
    if(code==kTdNoResponse||code==kTdNoReverse||code==kTdSeekExhausted)lr|=kLrBelowNoise;
    if(code==kTdPressure||code==kTdFault)lr|=kLrSensor;
    if(code==kTdTrip)lr|=kLrCurrentLimit;
    if(code==kTdPressureLimit)lr|=kLrPressureLimit;
    if(code==kTdStop)lr|=kLrUserStop;
    if(code==kTdNoNewInfo)lr|=kLrNoNewInfo;
  }else lr=0;
  M.reasons=lr;
  tune_.meta322=M;
}
bool Engine::tuneBestEffort(uint8_t code,const char* msg,uint32_t now){
  (void)now;
  tune_.quality|=kTqStageEnded|kTqLimited;tune_.limited=true;
  if(td_.rec){td_.warn_code=code;td_.warn_msg=msg?msg:"";td_.rev++;}
  SpeedConfig c;uint16_t quality=0;uint8_t offsets=0;
  if(rateSynthLimited(&c,&quality,&offsets)){
    c.model_origin=2;tune_.coeff_src=kMsPartial;tune_.quality|=quality;
    // R322 (a D3): an unvalidated probe model feeding the LIMITED rule is flagged exactly as rateSynth flags it
    if((!first_model_.valid&&first_model_.gain>0)||(!hi_close_model_.valid&&hi_close_model_.gain>0))tune_.quality|=kTqMisfit;
  }else {
    // No new measured model: keep failure as Failed so prior settings are preserved untouched.
    return false;
  }
  if(!validSpeedTuple(c))return false;
  tune_.spd_candidate=c;tune_.off_src=offsets;
  if(td_.rec){td_.spd.cand=c;td_.spd.off_src=offsets;td_.spd.result=3;td_.rev++;}
  return true;
}
void Engine::endForReplacement(uint32_t now){
  if(state_==RunState::Fault||state_==RunState::Stopped)return;
  handleStop(StopReason::Replaced,now);   // a running Tune ends as replaced (its rest and the Review rule in handleStop)
}
bool Engine::tuneRoomNeeded(float t) const{
  if(!fin(t))return false;
  t=clampf(t,0.0f,s_.target_max_mmh2o);
  return gauge_mm_>=t+kTuneOverMinMm;
}
void Engine::rateEndPend(uint8_t res,uint32_t t){
  const bool was=rp_.active;rp_.active=false;rp_.close=false;
  if(!was||!td_.rec)return;
  TdRatePend& r=td_.spd.rp;r.res=res;
  if(res==1){r.t_launch=t;const uint32_t g=elapsedMs(t,rp_.t_plan);r.gap_ms=(uint16_t)(g<0xFFFFu?g:0xFFFFu);}
  else if(r.n_exp<0xFF)++r.n_exp;
  td_.rev++;
}
// ---------------------------------------------------------------- R7 diagnostics (write-only evidence, never read by control)
static int tdPhIdx(TunePhase p) {
  switch (p) {
    case TunePhase::Baseline: return 0; case TunePhase::OpenPulse: return 1; case TunePhase::OpenObserve: return 2;
    case TunePhase::ClosePulse: return 3; case TunePhase::CloseObserve: return 4;
    case TunePhase::SeekSettle: return 5; case TunePhase::SeekBurst: return 6; case TunePhase::Rebaseline: return 7; default: return -1;
  }
}
static void tdSetOf(TdSet* o, const Settings& s) {
  o->pulse_us = s.pulse_us; o->neutral_us = s.neutral_us; o->pulse_min_ms = s.pulse_min_ms; o->pulse_max_ms = s.pulse_max_ms;
  o->invert = s.invert_dir; o->cur_zero_acq = s.cur_zero_acquired; o->zero_valid = s.zero_valid; o->pid_valid = s.pid.valid;
  o->trip_ma = s.trip_ma; o->limit = s.pressure_limit_mmh2o; o->target_max = s.target_max_mmh2o;
  o->zero_offset_pa = s.zero_offset_pa; o->cur_zero_mv = s.cur_zero_mv;
}
static bool tdSetSame(const TdSet& a, const TdSet& b) {
  return a.pulse_us == b.pulse_us && a.neutral_us == b.neutral_us && a.pulse_min_ms == b.pulse_min_ms && a.pulse_max_ms == b.pulse_max_ms &&
         a.invert == b.invert && a.cur_zero_acq == b.cur_zero_acq && a.zero_valid == b.zero_valid && a.pid_valid == b.pid_valid &&
         a.trip_ma == b.trip_ma && a.limit == b.limit && a.target_max == b.target_max && a.zero_offset_pa == b.zero_offset_pa && a.cur_zero_mv == b.cur_zero_mv;
}
static void tdClearRun(TuneDiag* d) {
  const uint32_t rev = d->rev, rs = d->req_seq, rt = d->req_t, id = d->run_id;
  const float rtg = d->req_target, rg = d->req_gauge;
  const uint8_t rst = d->req_stage, rr = d->req_result;
  const char* rw = d->req_why;
  memset((void*)d, 0, sizeof(*d));
  d->rev = rev; d->req_seq = rs; d->req_t = rt; d->run_id = id; d->req_target = rtg; d->req_gauge = rg;
  d->req_stage = rst; d->req_result = rr; d->req_why = rw ? rw : ""; d->fin_msg = ""; d->warn_msg = ""; d->apply = 0;   // R22J: warn_msg
  d->cur_pulse = -1;
  for (int o = 0; o < 2; ++o) for (int k = 0; k < kTdProbes; ++k) { d->fit[o][k].t28 = -1; d->fit[o][k].t63 = -1; }
  d->set_same = true;
}
void Engine::tdRequest(uint32_t now, float target, StartResult r, uint8_t stage, const char* why) {
  td_.req_seq++; td_.req_t = now; td_.req_target = target; td_.req_gauge = gauge_mm_;
  td_.req_stage = stage; td_.req_result = (uint8_t)r; td_.req_why = why ? why : ""; td_.rev++;
}
void Engine::tdBegin(uint32_t now, float target) {
  const uint32_t id = td_.run_id + 1;
  tdClearRun(&td_);
  td_.run_id = id; td_.rec = true; td_.active = true; td_.t_start = now; td_.target = target; td_.probe_req_ms = (uint16_t)tune_pulse_ms_;
  trBegin(id);
  tdSetOf(&td_.set0, s_);
  td_.trips0[0] = ep_.trips(Dir::Close); td_.trips0[1] = ep_.trips(Dir::Open); td_.hi0 = ep_.highDetached();
  td_.spd = TdSpeed(); td_.spd.u_hi = tune_hi_us_; td_.spd.period_ms = s_.spd_period_ms;
  td_.spd.max_us = pressurePwmMax(s_); td_.spd.min_us = s_.spd_min_us; td_.spd.gen = s_.generation;
  td_.ph[0].entered = true; td_.ph[0].t0 = now; td_.ph[0].visits = 1;
  td_next_[0] = td_next_[1] = 0;
  xs_seen_ = xs_n_.load(std::memory_order_acquire);
  td_.rev++;
}
void Engine::tdCmd(uint8_t kind, int us, int8_t dir, uint32_t t) {
  if (!td_.rec) return;
  if (td_.finalized && elapsedMs(t, td_.t_fin) > 2000) { td_.rec = false; return; }
  if (kind == kEvMove) { if (td_.n_move < 0xFFFFu) td_.n_move++; }
  else if (kind == kEvStopNeutral) { if (td_.n_stop_neutral < 0xFFFFu) td_.n_stop_neutral++; }
  else if (td_.n_safe < 0xFFFFu) td_.n_safe++;
  // R22: rate-stage commands own TdSpeed::cmd[], never pulse[]/ev[]/trace (their schemas stay unchanged).
  if (td_rate_ && !td_.finalized) {
    if (kind != kEvStopNeutral) { tdRateCmd(kind, us, dir, t); td_.rev++; return; }
    if (tr_ && td_.spd.n_rows > 0 && td_.spd.n_rows <= kTrRateCap) {
      TdRateRow& q = tr_->rate[td_.spd.n_rows - 1];
      if (q.start_t && !q.end_t) q.end_t = t;
    }
  }
  if (kind == kEvMove && dir != 0) td_.cur_pulse = td_in_seek_ ? (int8_t)2 : (int8_t)(dir > 0 ? 0 : 1);
  // Exploration bursts are listed in sk[] (with their requested/measured lengths); the 16-row ev[] ring keeps the identification
  // probes and every STOP/finalization event. Counters n_move/n_safe still count every command.
  const bool seek_cmd = td_.cur_pulse == 2 && kind != kEvStopNeutral && !td_.finalized;
  if (seek_cmd) { /* not stored in ev[] */ }
  else if (td_.ev_n < kTdEvents) {
    TdEvent& e = td_.ev[td_.ev_n++];
    e.t_ms = t; e.us = (int16_t)us; e.dir = dir; e.kind = kind;
  } else tdSat16(&td_.ev_dropped);
  if (td_.cur_pulse == 2) { /* exploration burst: sk[] row owns it */ }
  else if (kind == kEvMove && dir != 0) {
    const int i = dir > 0 ? 0 : 1;
    TdPulse& p = td_.pulse[i];
    p.dir = dir; p.started = true; p.ended = false; p.detached = false; p.start_t = t; p.start_us = (int16_t)us;
  } else if (td_.cur_pulse >= 0) {
    TdPulse& p = td_.pulse[td_.cur_pulse];
    if (p.started && (kind == kEvNeutral || kind == kEvStopNeutral) && !p.ended) { p.ended = true; p.end_t = t; p.end_us = (int16_t)us; }
    else if (p.started && kind == kEvDetach) {
      if (!p.ended) { p.ended = true; p.end_t = t; p.end_us = 0; }
      if (!p.detached) { p.detached = true; p.detach_t = t; }
    }
  }
  if ((td_.cur_pulse == 0 || td_.cur_pulse == 1) && !(td_.finalized && kind == kEvMove && dir != 0)) {
    if (kind == kEvMove && dir != 0) trOpen(td_.cur_pulse, t); else trEdge(td_.cur_pulse);
  } else if (td_.cur_pulse == 2 && (!td_.finalized || kind != kEvMove)) trSeekCmd(kind == kEvMove && dir == 0 ? (uint8_t)kEvNeutral : kind, t);
  if (kind == kEvDetach && td_.finalized) td_.rec = false;
  td_.rev++;
}
uint16_t Engine::refuseMask(uint32_t now,uint32_t& observed_epoch,Fault& current_fault,bool check_magnitude) const {
  uint16_t m = 0;
  if (qualification_hold_.load()) m |= kRfQualification;
  if (!(state_==RunState::Jog&&!goal_active_)&&!pressureUsable(now)) m |= kRfPressure;
  if ((maintenance_.load() || pairing_hold_.load())) m |= kRfMaint;
  if (render_hold_.load()) m |= kRfRender;
  if (storage_hold_.load()) m |= kRfStorage;
  if (recovery_hold_.load()) m |= kRfRecovery;
  if (stop_pending_.load(std::memory_order_seq_cst)) m |= kRfStop;
  observed_epoch=inputEpoch();
  if (command_epoch_ != observed_epoch) m |= kRfEpoch;
  if (!motorCurrentReady(now, &current_fault, true)) m |= kRfCurHealth;
  else if (check_magnitude && !(motion_cur_.ma < s_.trip_ma)) m |= kRfCurTrip;
  return m;
}
void Engine::tdRefuse(uint16_t mask,uint32_t at) {
  if (!tune_active_ || !td_.rec || td_.finalized) return;
  tdSat16(&td_.adm_refused); td_.adm_mask = mask; td_.adm_t = at; td_.rev++;
}
void Engine::tdReq(int idx, uint32_t now) {
  if (!td_.rec) return;
  TdPulse& p = td_.pulse[idx];
  if (p.attempts == 0) p.req_t = now;
  tdSat16(&p.attempts); p.dir = idx == 0 ? 1 : -1; p.req_ms = (uint16_t)(idx==0?tune_pulse_ms_:tune_close_ms_);
  td_.adm_mask = 0; td_.rev++;
}
void Engine::tdEnter(uint32_t now) {
  const int i = tdPhIdx(tune_.phase);
  if (!td_.rec || i < 0) return;
  td_.ph[i].entered = true; td_.ph[i].t0 = now; tdSat8(&td_.ph[i].visits); td_.rev++;
}
void Engine::tdCurrent(float ma, bool in_win) {
  if (!td_.rec || td_.finalized) return;
  const float a = ma < 0 ? -ma : ma;
  if (td_.cur_n < 0xFFFFFFF0u) td_.cur_n++;
  if (in_win && td_.cur_drive_n < 0xFFFFFFF0u) td_.cur_drive_n++;
  const float am = td_.ma_max < 0 ? -td_.ma_max : td_.ma_max;
  if (td_.cur_n == 1 || a > am) { td_.ma_max = ma; td_.ma_max_t = last_tick_; td_.ma_max_drive = in_win; }
  const int i = tdPhIdx(tune_.phase);
  if (i >= 0) {
    TdPhase& p = td_.ph[i];
    float& m = in_win ? p.ma_drive : p.ma_idle;
    const float cm = m < 0 ? -m : m;
    if (a > cm) m = ma;
    if (in_win) tdSat16(&p.cur_drive_n); else tdSat16(&p.cur_idle_n);
  }
  td_.rev++;
}
void Engine::tdProbe(int obs, int slot, uint32_t now) {
  if (!td_.rec) return;
  identify_.diagnostic(&td_.fit[obs][slot]);
  td_.fit_t[obs][slot] = now; td_.fit_have[obs] |= (uint8_t)(1u << slot); td_.rev++;
}
void Engine::tdFinish(uint8_t code, const char* msg, bool ok, uint32_t now) {
  if (!td_.rec || td_.finalized) return;
  // An asynchronous STOP can neutralize before this tick: no invented elapsed exposure.
  // Bit 8 makes the interrupted seek row/totals explicitly incomplete (zero is NOT no drive).
  if(tune_.phase==TunePhase::SeekBurst && move_dir_!=0 && td_.sk_n>0 && td_.sk_n<=kTdSeekRows){td_.sk[td_.sk_n-1].flags|=8;td_.rev++;}
  if (tune_.phase == TunePhase::OpenObserve) {
    tdProbe(0, 3, now);
    if (tune_attempt_ > 0 && tune_attempt_ <= kTdAttempts && td_.att[tune_attempt_ - 1].outcome == 0) { LagFitDiag f; identify_.diagnostic(&f); tdAttemptEnd(ok ? 1 : 3, f, now); }
  }
  else if (tune_.phase == TunePhase::CloseObserve) tdProbe(1, 3, now);
  if (tr_ && tune_.phase == TunePhase::RatePulse && move_dir_ != 0 && td_.spd.n_rows > 0 && td_.spd.n_rows <= kTrRateCap) { tr_->rate[td_.spd.n_rows - 1].flags |= 8; }   // interrupted rectangle
  { tdRateId(); if (!ok && td_.spd.result == 0) td_.spd.result = 2; }
  td_.fail = ok ? (code == kTdLimited ? (uint8_t)kTdLimited : (uint8_t)kTdOk) : code; td_.fin_msg = msg ? msg : ""; td_.fin_phase = (uint8_t)tune_.phase;
  td_.quality = tune_.quality; td_.q_neg = tune_.q_rows_negative; td_.limited = tune_.limited; td_.requested = tune_.requested;   // R22J
  td_.t_fin = now; td_.finalized = true; td_.active = false; td_.rev++;
  trClose(code == kTdStop ? (uint8_t)kTrWhyStop : (code == kTdFault ? (uint8_t)kTrWhyFault : (uint8_t)kTrWhyRunEnd));
}
void Engine::tdAttemptEnd(uint8_t outcome, const LagFitDiag& f, uint32_t now) {
  if (!td_.rec || tune_attempt_ == 0 || tune_attempt_ > kTdAttempts) return;
  TdAttempt& a = td_.att[tune_attempt_ - 1];
  a.outcome = outcome; a.stage = f.stage; a.n = f.n; a.end = f.end; a.amp = f.amp; a.amp_gate = f.amp_gate; a.t_end = now;
  a.deliv_ms = td_.pulse[0].delivered_ms;
  td_.rev++;
}
void Engine::tdDrainStop() {
  const uint32_t n = xs_n_.load(std::memory_order_acquire);
  if (n == xs_seen_) return;
  const uint32_t k = n - xs_seen_;
  xs_seen_ = n;
  if (!td_.rec) return;
  if (k > 1) { const uint32_t add = k - 1; td_.n_stop_neutral = (uint16_t)(td_.n_stop_neutral + add > 0xFFFFu ? 0xFFFFu : td_.n_stop_neutral + add); }
  td_.stop_seen_t = last_tick_;
  tdCmd(kEvStopNeutral, xs_us_.load(std::memory_order_relaxed), 0,xs_t_.load());
}
void Engine::tdRateCmd(uint8_t kind, int us, int8_t dir, uint32_t t) {
  if (!tr_ || td_.spd.n_rows == 0 || td_.spd.n_rows > kTrRateCap) return;
  TdRateRow& p = tr_->rate[td_.spd.n_rows - 1];
  if (kind == kEvMove && dir != 0) { if (!p.start_t) { p.start_t = t; p.start_us = (int16_t)us; } }
  else if (p.start_t && kind == kEvNeutral && !p.end_t) p.end_t = t;
  else if (p.start_t && kind == kEvDetach) { if (!p.end_t) p.end_t = t; p.detached = 1; }
}
void Engine::tdRateId() {
  TdRateIdent& o = td_.spd.id;
  for (int k = 0; k < 2; ++k) {
    const RateDir& d = rid_.d[k]; TdRateDir& x = o.d[k];
    x.u_stall = d.u_stall; x.u_move = d.u_move; x.u_next = d.u_next; x.n = d.n; x.done = d.done ? 1 : 0; x.fail = d.fail;
    x.r_hi = d.r_hi; x.se_hi = d.se_hi; x.k = d.k; x.se_k = d.se_k; x.k_up = d.k_up; x.u0 = d.u0; x.se_u0 = d.se_u0; x.u0_low = d.u0_low; x.start = rid_.start[k];
    x.budget = d.budget ? 1 : 0; x.birge = d.birge; x.cz = d.cz; x.lof = d.lof; x.lofq = d.lofq;
  }
  o.theta = rid_.theta; o.tc = rid_.tc; o.gain = rid_.gain; o.stage = rid_.stage;
  td_.rev++;
}
void Engine::fillRatePage(int page, RatePage* o) const {
  *o = RatePage();
  if (!tr_) { o->err = kTrUnavailable; return; }
  o->run = tr_->rate_run; o->n = tr_->rate_n < kTrRateCap ? tr_->rate_n : (uint8_t)kTrRateCap;
  if (page < 0 || page * kTrRatePage >= kTrRateCap) { o->err = kTrRange; return; }
  o->first = (uint8_t)(page * kTrRatePage);
  for (int i = o->first; i < o->n && o->cnt < kTrRatePage; ++i) o->rows[o->cnt++] = tr_->rate[i];
}
void Engine::fillVgPage(VgPage* o, int page) const {
  *o = VgPage();
  if (!tr_) return;
  const Variogram& v = tr_->vg;
  o->run = tr_->run; o->K = v.K; o->segs = v.segs; o->n = v.n; o->d = v.d; o->step = v.step;
  o->vg = nm_.vg; o->q = nm_.q; o->sill = nm_.vg ? nm_.sdv * nm_.sdv : 0; o->infl_lr = nm_.infl_lr; o->df = nm_.df; o->tcrit = nm_.tcrit;
  for (int k = 0; k <= kVgMaxLag; ++k) o->g[k] = v.g[k];
  // R22C: support summary; page >= 0 copies one page of the model points beyond K (the committed model the decisions use)
  const VgLong& L = v.lg;
  o->lsup = L.lsup; o->sup = nm_.vg ? nm_.sup : 0; o->nl = nm_.vg ? L.nl : 0; o->nseg = L.nseg; o->q2 = L.q2;
  for (int i = 0; i < kVgLongSegs; ++i) o->seg[i] = L.seg[i];
  if (page >= 0) {
    o->first = (uint8_t)(page * kVgLongPage < 0xFF ? page * kVgLongPage : 0xFF);
    for (int i = o->first; i < o->nl && o->cnt < kVgLongPage; ++i) { o->hl[o->cnt] = L.hl[i]; o->gl[o->cnt++] = L.gl[i]; }
  }
}
void Engine::fillTuneDiag(TuneDiag* o) const {
  *o = td_;
  o->now_ms = last_tick_; o->live_phase = (uint8_t)tune_.phase;
  tdSetOf(&o->set1, s_);
  o->set_same = !td_.run_id || tdSetSame(td_.set0, o->set1);
  o->d_trips_open = ep_.trips(Dir::Open) - td_.trips0[1]; o->d_trips_close = ep_.trips(Dir::Close) - td_.trips0[0];
  o->d_idle_hi = ep_.highDetached() - td_.hi0;
}
// ---------------------------------------------------------------- R10 early-response trace
// One row per DISTINCT pressure acquisition (new PressureSample::seq), stamped with the sample's own t_ms, at the native cadence. Every write is
// O(1) except trOpen, which copies the fixed pre-roll ring (at most kTrPre rows) once per identification pulse command.
static void trSat16(uint16_t* v, uint32_t add) { const uint32_t s = (uint32_t)*v + add; *v = s > 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)s; }
static void trClearDir(TrDir& d) {
  d.st = kTrNone; d.why = kTrWhyNone; d.att = 0; d.repl = 0; d.fl = 0;
  d.n = d.pre_n = d.over = d.dup = d.stale = d.inval = d.miss = 0; d.cs = d.ce = d.cd = 0; d.rev++;
}
static void trAdd(TrDir& d, const TrRow& r) {
  if (r.flg & (kTrSameT | kTrBackT | kTrSeqBack)) trSat16(&d.stale, 1);
  if (!(r.flg & kTrValid)) trSat16(&d.inval, 1);
  if (r.miss) trSat16(&d.miss, r.miss);
  if (d.n < kTrCap) d.rows[d.n++] = r; else trSat16(&d.over, 1);
  d.rev++;
}
bool Engine::attachTraceStorage(TuneTrace* mem) {
  if (!mem || tr_ || mem->bound) return false;
  if (state_ != RunState::Stopped || td_.active || tune_active_) return false;
  if (mem->run != 0 || mem->ring_n != 0 || mem->prev_have || mem->d[0].st != kTrNone || mem->d[1].st != kTrNone || mem->d[0].rev != 0 || mem->d[1].rev != 0 || mem->rate_run != 0 || mem->rate_n != 0) return false;
  mem->bound = true;
  tr_ = mem;
  return true;
}
void Engine::trBegin(uint32_t run) {
  if (!tr_) return;
  tr_->run = run;
  trClearDir(tr_->d[0]); trClearDir(tr_->d[1]);
  tr_->rate_run = run; tr_->rate_n = 0;
  for (int i = 0; i < kTrRateCap; ++i) tr_->rate[i] = TdRateRow();
}
void Engine::trSample(const PressureSample& p) {
  if (!tr_) return;
  TrRow r;
  r.t_ms = p.t_ms; r.seq = p.seq;
  uint8_t f = 0;
  if (pressureSensorOk(p)) f |= kTrValid;
  if (p.atm_valid) f |= kTrAtm;
  float pa = 0;
  if (gaugeOf(p, &pa)) {
    float mm = pa / kPaPerMmH2O;
    if (mm > 99999.0f) mm = 99999.0f; else if (mm < -99999.0f) mm = -99999.0f;
    r.mm = mm; f |= kTrGauge;
  }
  if (!tr_->prev_have) f |= kTrFirst;
  else {
    const int32_t dt = (int32_t)(p.t_ms - tr_->prev_t), ds = (int32_t)(p.seq - tr_->prev_seq);
    if (dt == 0) f |= kTrSameT; else if (dt < 0) f |= kTrBackT;
    if (ds <= 0) f |= kTrSeqBack;
    else if (ds > 1) { f |= kTrGap; r.miss = (uint8_t)(ds - 1 > 255 ? 255 : ds - 1); }
  }
  const int32_t lag = (int32_t)(last_tick_ - p.t_ms);
  r.lag_ms = (int16_t)(lag > 32767 ? 32767 : (lag < -32768 ? -32768 : lag));
  r.flg = f;
  tr_->prev_have = true; tr_->prev_t = p.t_ms; tr_->prev_seq = p.seq;
  if (tr_->ring_n < kTrPre) { tr_->ring[(tr_->ring_head + tr_->ring_n) % kTrPre] = r; tr_->ring_n++; }
  else { tr_->ring[tr_->ring_head] = r; tr_->ring_head = (uint8_t)((tr_->ring_head + 1) % kTrPre); }
  for (int i = 0; i < 2; ++i) if (tr_->d[i].st == kTrCollecting) trAdd(tr_->d[i], r);
}
void Engine::trDup() {
  if (!tr_) return;
  for (int i = 0; i < 2; ++i) if (tr_->d[i].st == kTrCollecting) { trSat16(&tr_->d[i].dup, 1); tr_->d[i].rev++; }
}
void Engine::trOpen(int i, uint32_t t) {
  if (!tr_) return;
  TrDir& o = tr_->d[1 - i];
  if (o.st == kTrCollecting) { o.st = kTrClosed; o.why = kTrWhyNextPulse; o.rev++; }
  TrDir& d = tr_->d[i];
  const bool seek = (d.fl & kTrIsSeek) != 0;   // the exploration record is not an earlier identification attempt
  const bool had = d.st != kTrNone && !seek;
  const uint8_t att = seek ? (uint8_t)0 : d.att, repl = seek ? (uint8_t)0 : d.repl;
  const uint32_t rev = d.rev;
  trClearDir(d);
  d.rev = rev + 1;
  d.att = att < 255 ? (uint8_t)(att + 1) : att;
  d.repl = (had && repl < 255) ? (uint8_t)(repl + 1) : repl;
  d.st = kTrCollecting; d.cs = t;
  for (uint8_t k = 0; k < tr_->ring_n; ++k) trAdd(d, tr_->ring[(tr_->ring_head + k) % kTrPre]);
  d.pre_n = d.n;
}
// The first exploration burst of a run: its command start opens the record (slot 0, origin seek) and its own neutral/detach commands are the
// only edges it accepts (td_.sk_n is 1 from its row opening until the next exploration row opens). Written under the same state lock.
void Engine::trSeekCmd(uint8_t kind, uint32_t t) {
  if (!tr_) return;
  TrDir& d = tr_->d[0];
  if (kind == kEvMove) {
    if (td_.sk_n == 0 && d.st == kTrNone && tr_->d[1].st == kTrNone) {
      trClearDir(d);
      d.fl = kTrIsSeek; d.att = 1; d.st = kTrCollecting; d.cs = t;
      for (uint8_t k = 0; k < tr_->ring_n; ++k) trAdd(d, tr_->ring[(tr_->ring_head + k) % kTrPre]);
      d.pre_n = d.n;
    }
    return;
  }
  if (!(d.fl & kTrIsSeek) || td_.sk_n != 1) return;
  if (kind != kEvNeutral && kind != kEvStopNeutral && kind != kEvDetach) return;
  if (!(d.fl & kTrHaveCe)) { d.fl |= kTrHaveCe; d.ce = t; }
  if (kind == kEvDetach && !(d.fl & kTrHaveCd)) { d.fl |= kTrHaveCd; d.cd = t; }
  d.rev++;
}
void Engine::trEdge(int i) {
  if (!tr_) return;
  TrDir& d = tr_->d[i];
  if (d.st == kTrNone) return;
  const TdPulse& p = td_.pulse[i];
  if (d.st == kTrClosed) {
    // A closed record only receives the edges its own run still has to write (STOP/fault neutral, hold detach). A later accepted jog or hold
    // overwrites the legacy pulse record with another start time, and from then on its edges are not this record's.
    if (!p.started || p.start_t != d.cs) return;
    const bool ce = p.ended && !(d.fl & kTrHaveCe), cd = p.detached && !(d.fl & kTrHaveCd);
    if (!ce && !cd) return;
    if (ce) { d.fl |= kTrHaveCe; d.ce = p.end_t; }
    if (cd) { d.fl |= kTrHaveCd; d.cd = p.detach_t; }
    d.rev++;
    return;
  }
  d.fl = (uint8_t)((d.fl & kTrIsSeek) | (p.ended ? kTrHaveCe : 0) | (p.detached ? kTrHaveCd : 0)); d.ce = p.end_t; d.cd = p.detach_t; d.rev++;
}
void Engine::trClose(uint8_t why) {
  if (!tr_) return;
  for (int i = 0; i < 2; ++i) if (tr_->d[i].st == kTrCollecting) { tr_->d[i].st = kTrClosed; tr_->d[i].why = why; tr_->d[i].rev++; }
}
bool Engine::trActive() const { return td_.active || (tr_ && (tr_->d[0].st == kTrCollecting || tr_->d[1].st == kTrCollecting)); }
static void trSum(const TrDir& d, TrSummary* s) {
  s->st = d.st; s->why = d.why; s->att = d.att; s->repl = d.repl; s->org = (d.fl & kTrIsSeek) ? (uint8_t)kTrOrgSeek : (uint8_t)kTrOrgIdent; s->have_ce = (d.fl & kTrHaveCe) != 0; s->have_cd = (d.fl & kTrHaveCd) != 0;
  s->n = d.n; s->pre_n = d.pre_n; s->over = d.over; s->dup = d.dup; s->stale = d.stale; s->inval = d.inval; s->miss = d.miss;
  s->cs = d.cs; s->ce = d.ce; s->cd = d.cd; s->rev = d.rev;
}
void Engine::fillTraceInfo(TuneTraceInfo* o) const {
  if (!tr_) { *o = TuneTraceInfo(); o->active = trActive(); return; }
  o->run = tr_->run; o->active = trActive();
  trSum(tr_->d[0], &o->d[0]); trSum(tr_->d[1], &o->d[1]);
}
void Engine::fillTracePage(int dir, bool bind, uint32_t run, uint32_t off, TuneTracePage* o) const {
  const int di = dir == 1 ? 1 : 0;
  if (!tr_) {
    o->err = kTrUnavailable; o->dir = (uint8_t)di; o->run = 0; o->active = trActive(); o->off = 0; o->cnt = 0; o->last = false; o->sum = TrSummary();
    return;
  }
  const TrDir& d = tr_->d[di];
  o->err = kTrOk; o->dir = (uint8_t)di; o->run = tr_->run; o->active = trActive(); o->off = 0; o->cnt = 0; o->last = false;
  trSum(d, &o->sum);
  if (bind && run != tr_->run) { o->err = kTrStaleRun; return; }
  if (o->active) { o->err = kTrActive; return; }
  if (d.st == kTrNone) { o->err = kTrUnavailable; return; }
  if (off > d.n) { o->err = kTrRange; return; }
  const uint32_t left = d.n - off;
  const uint16_t cnt = (uint16_t)(left < (uint32_t)kTrPage ? left : (uint32_t)kTrPage);
  for (uint16_t k = 0; k < cnt; ++k) o->rows[k] = d.rows[off + k];
  o->off = (uint16_t)off; o->cnt = cnt; o->last = off + cnt >= d.n;
}
// ---------------------------------------------------------------- tick
// ---------------------------------------------------------------- R22E servo output supervision
// The HAL observer (pc_hal.h OutputObs) is queried every tick. While a directional write is active, the operation ends with
// Fault::Output when the register readback proves a misconfiguration (setup frequency, timer, GPIO21 routing, written duty or
// the re-enabled input buffer), or when no rising pad edge was seen for kOutObsPeriods periods of the frequency read back from the
// timer: one period for the LEDC duty update at the next period boundary, then three consecutive expected edges all absent. A
// drive shorter than that window is not judged. A setup failure (ledcSetup returned 0) refuses a Run/Jog before its first write.
// This judges the configured/on-chip output path only; it is not evidence of servo shaft or valve motion either way.
void Engine::outputSupervise(uint32_t now){
  OutputObs o;
  out_have_=act_.outputObs(&o);
  if(!out_have_)return;
  out_last_=o;
  if(state_==RunState::Fault){out_drive_t0_=0;return;}
  if((o.cfg_fault&kOcSetup)&&(state_==RunState::Run||state_==RunState::Jog)){out_drive_t0_=0;enterFault(Fault::Output,now);return;}
  if(move_dir_==0||!out_en_){out_drive_t0_=0;return;}
  if(out_drive_t0_==0)out_drive_t0_=now?now:1u;
  if(!o.cfg_ok){out_drive_t0_=0;enterFault(Fault::Output,now);return;}
  const uint32_t hz=o.timer_hz?o.timer_hz:o.setup_hz;
  if(!hz)return;                                   // unreachable with cfg_ok (kOcSetup/kOcTimer); no judgement without a period
  const uint32_t win_ms=(kOutObsPeriods*1000u+hz-1u)/hz;
  if(elapsedMs(now,out_drive_t0_)<win_ms||!o.armed||o.armed_us<win_ms*1000u)return;
  if(o.last_rise_age_us>=win_ms*1000u){out_drive_t0_=0;enterFault(Fault::Output,now);}
}
// R22E: pressure and output evidence of the last one-shot drive, sampled while it is active and for kSeekSettleMinMs after its
// neutral edge (the same settle minimum the exploration waits); the record never claims a settled level or shaft position.
void Engine::jogTrack(uint32_t now){
  if(jog_st_.outcome==JogOutcome::None||!jog_st_.t_start)return;
  const bool tail=jog_st_.outcome!=JogOutcome::Active&&jog_st_.t_end&&elapsedMs(now,jog_st_.t_end)>kSeekSettleMinMs;
  if(tail)return;
  float pa=0;
  if(p_have_&&gaugeOf(p_,&pa)&&sampleAge(now,p_.t_ms)<=kPressureFreshMs&&(int32_t)(p_.t_ms-jog_st_.t_start)>0){jog_st_.p_end=pa/kPaPerMmH2O;jog_st_.p_end_valid=true;}
  if(jog_st_.outcome==JogOutcome::Active){const float pk=ep_.peakMa();if(pk>jog_st_.peak_ma)jog_st_.peak_ma=pk;}
  if(out_have_&&(jog_st_.outcome==JogOutcome::Active||!jog_st_.out_obs)){jog_st_.out_obs=true;jog_st_.out_cfg_ok=out_last_.cfg_ok;
    if(out_last_.armed){jog_st_.out_rises=out_last_.rises;jog_st_.out_w_us=out_last_.w_last_us;}}
}
void Engine::tick(uint32_t now) {
  last_tick_=now;now=outputNow();last_tick_=now;
  // 1) 하드웨어 STOP 버튼 (누르는 순간 + 구동 계열 상태에서는 눌린 동안 매 tick)
  btn_down_ = act_.stopButton();
  if (btn_down_ && (!btn_prev_ || state_ == RunState::Run || state_ == RunState::Jog || state_ == RunState::Cal))
    { qual_.event(qStopDetected,outputNow());requestStop(StopReason::Button); }
  btn_prev_ = btn_down_;
  tdDrainStop();
  // 2) STOP 은 같은 tick 의 어떤 경로보다 우선
  if (stop_pending_.exchange(false, std::memory_order_seq_cst))
    handleStop((StopReason)stop_reason_.load(std::memory_order_acquire), now);
  if(neutral_tail_&&!act_.controlNeutralPending()){if(move_dir_==0)noteNeutralTail(now);else neutral_tail_=false;}
  // 3) 전류 샘플: 트립은 다른 어떤 제어 로직보다 먼저
  if ((state_ == RunState::Run || state_ == RunState::Jog) && command_epoch_ != inputEpoch())
    handleStop(StopReason::User, now);

  if(!tuneLeaseTick(now,false))return; // attribute samples only up to an independently expired rectangle
#if PC_CORE_MINIMAL
  // Genuine output faults beat the exact dwell row. A completed native
  // compare is reconciled by the retreat owner instead of supervising OFF.
  if(!bo_active_&&!bo_pending_)outputSupervise(now);
#endif
#if PC_CORE_MINIMAL
  updatePressureDerived(now);
  drainCurrent(now);
#else
  drainCurrent(now);
  updatePressureDerived(now);
#endif
  if(PC_CORE_MINIMAL&&neutral_tail_&&act_.controlNeutralPending()){
    Fault f=Fault::None;
    if(!motorCurrentReady(now,&f,true)){enterFault(f,now);return;}
  }
  if(!tuneLeaseTick(outputNow(),true))return;
#if PC_CORE_MINIMAL
  if(bo_active_&&act_.tuneExpiry(command_epoch_)!=TuneExpiry::NativeExpired&&
     (int32_t)(now-bo_wall_)<0) outputSupervise(now);
#else
  outputSupervise(now);
#endif
  jogTrack(now);
  // 정지 후 중립 유지 -> 분리
  if (hold_active_ && state_ != RunState::Run && state_ != RunState::Jog && elapsedMs(now, hold_since_) >= kStopHoldMs) {
    hold_active_ = false;
    if (s_.detach_after_stop && !neutral_tail_ && servo_us_.load(std::memory_order_relaxed) != 0) writeSafe(0);
  }
  // Main116: while an endpoint backoff is pending or driving it alone decides the OUTPUT of this tick; the operation's own output tick
  // resumes at the next one after its end. Main116 v3 (P3): a Manual / Program Run's ordinary CALCULATION keeps going meanwhile (runCalc:
  // Program reference / phase clock, pressure rules, speed-PID decisions on each new pressure sample with their current-ring antiwindup and
  // Ki unwind), publishing nothing; no reset, dwell or second action. A Tune keeps its source-specific leg accounting (no tuneTick: the
  // reverse input is never a tuning measurement); a jog / Goal / direct operation has no calculation to carry.
  if (bo_active_ || bo_pending_) {
#if PC_CORE_MINIMAL
    if(bo_ctx_==kBcRun)runCalc(now);
    if(bo_active_||bo_pending_)coreRetreatTick(now);
#else
    if (state_ == RunState::Run || state_ == RunState::Jog) {
      if (state_ == RunState::Run && !tune_active_ && bo_ctx_ == kBcRun) runCalc(now);
      if (bo_active_ || bo_pending_) backoffTick(now);   // runCalc may already have ended it (a genuine fault)
    } else backoffAbort(kBwState, now);
#endif
    return;
  }
  if(PC_CORE_MINIMAL&&state_==RunState::Run&&bo_st_.t_end&&bo_ctx_!=kBcDirect&&
     elapsedMs(now,bo_st_.t_end)<kCurrentFreshMs&&(int32_t)(c_.t_ms-bo_st_.t_end)<=0&&
     !currentHealthy(now,nullptr,true))return;
  switch (state_) {
    case RunState::Run: runTick(now); break;
    case RunState::Jog: jogTick(now); break;
    case RunState::Cal: calTick(now); break;
    default: break;
  }
}
// ---------------------------------------------------------------- R22J195 Manual time limit, owner side
void Engine::jogTick(uint32_t now) {
  if (goal_active_) { goalTick(now); return; }
  if (direct_on_) { directTick(now); return; }   // Main113
  Fault why;
  if (jog_pending_) {
    if (!currentHealthy(now, &why, false)) { enterFault(why, now); return; }
    if (ep_.blocked(jog_dir_)) { finishJog(now); return; }
    if (!applyPulse(jog_dir_, jog_ms_, now)) return;   // 정지 요청이 끼어듦: 다음 tick 에서 처리
    jog_pending_ = false;
    jog_st_.t_start = pulse_start_;   // R22E
    return;
  }
  if (move_dir_ == 0) { finishJog(now); return; }
  if (!currentHealthy(now, &why, false)) { enterFault(why, now); return; }
  const uint32_t el = elapsedMs(now, pulse_start_);
  if (el >= jog_ms_ || el >= kHardPulseCapMs) finishJog(now);
}
// --- 프로그램 시간 (센서 상태와 무관하게 단조 시간으로 진행) --- (Main116 v3: one copy, shared by runTick and runCalc)
bool Engine::programClock(uint32_t now) {
  if (source_ != RunSource::Program) return true;
  if (phase_ == ProgPhase::Ready) { elapsed_ms_ = 0; target_ = prog_p0_; return true; }   // R22J142: aligned / re-prepared, clock 0
  if (phase_ == ProgPhase::Done) { elapsed_ms_ = prog_dur_ms_; target_ = prog_pend_; return true; }   // R22J142: end hold, clock frozen
  const uint32_t el = elapsedMs(now, run_start_ms_);
  if (el < prog_delay_ms_) {
    phase_ = ProgPhase::Delay;
    elapsed_ms_ = 0;
    target_ = prog_.pressure[0];
    return true;
  }
  phase_ = ProgPhase::Running;
  const uint32_t t = el - prog_delay_ms_;
  elapsed_ms_ = t;
  if (t >= prog_dur_ms_) { completeProgram(now); return false; }
  target_ = clampf(sampleProgram(prog_, (float)t / (float)prog_dur_ms_), 0.0f, s_.target_max_mmh2o);   // R22J: never above the ceiling
  return true;
}
// --- 압력 센서 정책 (명세 13장: 3 s / 10회) --- the fault rule of an unusable pressure (Main116 v3: one copy, shared)
bool Engine::pressureFaulted(uint32_t now) {
  if (p_fail_ >= (uint32_t)kPressureFailMax) { enterFault(Fault::PressureSensor, now); return true; }
  if (elapsedMs(now, p_bad_since_) >= kPressureFaultMs) { enterFault(p_fail_ > 0 ? Fault::PressureSensor : Fault::PressureStale, now); return true; }
  return false;
}
// Continue tracking and the program clock while the endpoint relief owns output.
void Engine::runCalc(uint32_t now) {
  if (!programClock(now)) return;
  const bool pok = pressureUsable(now);
  if (!pok) {
    spd_.suspend();   // unavailable pressure contributes no I or derivative interval (as runTick)
    if (!p_bad_) { p_bad_ = true; p_bad_since_ = now; }
    pressureFaulted(now);
    return;
  }
  p_bad_ = false;
  // PID sees pressure and uses qualified filtered history for anti-windup;
  // current health is an ordinary output gate, not a reason to reset PID.
  if(!PC_CORE_MINIMAL&&!currentHealthy(now,nullptr,false))return;
  if (p_.seq != pid_seq_ && (int32_t)(p_.t_ms - spd_evid_t_) > 0) {
    act_.hybrid.request = speedStep(now, true); pid_seq_ = p_.seq; spd_evid_t_ = p_.t_ms;
    if (bo_st_.calc < 0xFFFFu) ++bo_st_.calc;
  }
}
void Engine::runTick(uint32_t now) {
  if (tune_active_) { tuneTick(now); return; }
  if (!programClock(now)) return;
  const bool pok = pressureUsable(now);
  if (!pok) {
    spd_.suspend();
    if (!p_bad_) { p_bad_ = true; p_bad_since_ = now; }
    if (pressureFaulted(now)) return;
  } else {
    p_bad_ = false;
  }
  speedTick(now, pok);
}
// Shared Manual/Program PWM tracker. Fresh pressure samples update the PID;
// the finite native plan owns the PWM carrier and expires on input loss.
const SpeedConfig& Engine::spdCfg() const {
  if (validSpeedTuple(s_.spd) && s_.spd_src!=kMsInitial) return s_.spd;
  return initialPressureController();
}
float Engine::speedStep(uint32_t now,bool admitted){
  (void)now;
  const SpeedConfig& c=spdCfg();   // R22J: the saved tuple, or the provisional one while active
  const float vo=(float)pressurePwmMax(s_)-(float)c.open_us,vc=(float)pressurePwmMax(s_)-(float)c.close_us;
  const float request=spd_.step(c,target_,gauge_mm_,p_.t_ms,vo>0?vo:0,vc>0?vc:0,!ep_.blocked(Dir::Open),!ep_.blocked(Dir::Close),admitted,s_.deadband_mmh2o,s_.i_share_pct,cring_,ch_,cn_,&s_,cring_ma_,c_aw_trimmed_);
  c_aw_trimmed_=false;
  while(cn_&&(int32_t)(cring_[ch_].t_ms-p_.t_ms)<=0){ch_=(ch_+1)%32;--cn_;}
  return request;
}
bool Engine::speedCommand(float v,Dir* d,int* us) const {
  if(!fin(v)||v==0)return false;   // subminimum: nothing is issued (stays neutral/detached)
  const bool open=v>0;
  float off=(float)(open?spdCfg().open_us:spdCfg().close_us)+fabsf(v);
  if(off>(float)pressurePwmMax(s_))off=(float)pressurePwmMax(s_);            // saturation within the bound maximum offset
  const int o=(int)lroundf(off);
  if(o<1)return false;
  const bool plus=open!=s_.invert_dir;                              // same mapping/inversion as pulseUs()
  int u=(int)s_.neutral_us+(plus?o:-o);
  if(u<500)u=500;
  if(u>2500)u=2500;
  *d=open?Dir::Open:Dir::Close;*us=u;
  return true;
}
void Engine::speedTick(uint32_t now,bool pok){
  HybridDuty& h=act_.hybrid;
  Fault why;
  const bool current_ok=currentHealthy(now,&why,false);
  if(!pok||!current_ok){
    // A pressure-only data wait is not STOP/Fault: remove output permission
    // until genuinely fresh inputs return, but do not strand a healthy RUN owner.
    const bool wait_owner=!pok&&current_ok&&state_==RunState::Run&&fault_==Fault::None&&
      !qualification_hold_.load()&&!(maintenance_.load() || pairing_hold_.load())&&!storage_hold_.load()&&!recovery_hold_.load()&&
      !stop_pending_.load(std::memory_order_seq_cst)&&command_epoch_==inputEpoch();
    if(wait_owner)act_.controlRetire();else act_.controlRevoke();
    h.clear();writeSafe(0);move_dir_=0;ctl_=C_WAIT;
    if(!current_ok)enterFault(why,now);
    return;
  }
  // PID advances on every new increasing pressure acquisition, independently of
  // duty phase, reservation or reverse. Those select output, not integration.
  if(p_.seq!=pid_seq_&&(int32_t)(p_.t_ms-spd_evid_t_)>0){
    h.request=speedStep(now,true);pid_seq_=p_.seq;spd_evid_t_=p_.t_ms;
  }
  const int8_t dir=h.request>0?1:h.request<0?-1:0;
  if(!dir){h.clear();act_.controlRetire();servo_us_.store(0);move_dir_=0;ctl_=C_WAIT;
    return;}
  const uint32_t T=s_.spd_period_ms;
  bool cycle=false;
  if(!h.valid||h.dir!=dir||h.epoch!=command_epoch_){const float request=h.request;h.clear();h.request=request;h.valid=true;h.dir=dir;h.epoch=command_epoch_;h.anchor=now;cycle=true;}
  const uint32_t index=(now-h.anchor)/T;
  if(index!=h.index){if(index-h.index>1)h.residual=0;h.index=index;cycle=true;}
  if(cycle){
    h.latched=h.request;
    const float maximum=(float)pressurePwmMax(s_)-(dir>0?spdCfg().open_us:spdCfg().close_us);
    const float minimum=maximum*s_.min_drive_pct*.01f;
    if(!(maximum>0&&minimum>0)){act_.controlRevoke();h.clear();writeSafe(0);move_dir_=0;ctl_=C_WAIT;return;}
    if(fabsf(h.latched)>=minimum){h.on_ms=(uint16_t)T;h.residual=0;}
    else {
      const float budget=h.residual+T*fabsf(h.latched)/minimum;
      // LEDC is 50Hz and a boundary-coincident 20ms interval can miss both
      // latches. 21ms (> one carrier frame) is the qualified delivery quantum.
      // Keep ONLY <21ms rounding debt; never replay a stale cycle. 50/50 exact.
      h.on_ms=budget<21?0:(uint16_t)fminf((float)T,floorf(budget));
      h.residual=budget-h.on_ms;h.latched=dir*minimum;
    }
  }
  Dir d=dir>0?Dir::Open:Dir::Close;int us=0;
  if(!speedCommand(h.latched,&d,&us))return;
  if(hook_)hook_(hook_ctx_,1);
  if(!gateAcquire())return;
  now=outputNow();updatePressureDerived(now);
  const bool owner=!qualification_hold_.load()&&!(maintenance_.load() || pairing_hold_.load())&&!storage_hold_.load()&&!recovery_hold_.load()&&
   !stop_pending_.load(std::memory_order_seq_cst)&&command_epoch_==inputEpoch();
  const bool inputs=pressureUsable(now)&&motorCurrentReady(now,nullptr,true);
  const bool continuing=PC_CORE_MINIMAL&&ordinaryCurrentContinuation(now,dir,us);
  const bool admit=owner&&inputs&&(motion_cur_.ma<s_.trip_ma||continuing)&&!ep_.blocked(d);
  if(!admit){
   // A directional endpoint is not STOP. Retire the old native selection and
   // its deadlines, not the operation: fresh opposite PID output must remain
   // publishable in this exact epoch. While an endpoint remains latched, a
   // still-high current can also withhold the opposite request: retire that
   // selection without destroying its owner; emit nothing until current is low.
   // An expired input lease also waits detached for a fresh acquisition; it
   // never grants an edge. STOP/Fault/other owner refusals stay irreversible.
   if(owner&&(!inputs||motion_cur_.ma>=s_.trip_ma||ep_.blocked(Dir::Open)||ep_.blocked(Dir::Close)))act_.controlRetire();
   else {act_.controlRevoke();h.clear();}
   writeSafe(0);move_dir_=0;ctl_=C_WAIT;gateRelease();return;
  }
  // A render reservation inhibits NEW ON/direction/reverse edges natively. Existing
  // same-direction contiguous drive is allowed, not an implicit STOP or PID freeze.
  const uint32_t pa=sampleAge(now,p_.t_ms),ca=sampleAge(now,c_.t_ms);
  uint32_t lease=s_.pulse_max_ms<kHardPulseCapMs?s_.pulse_max_ms:kHardPulseCapMs;
  lease=lease<kPressureFreshMs-pa?lease:kPressureFreshMs-pa;lease=lease<kCurrentFreshMs-ca?lease:kCurrentFreshMs-ca;
  NativePlan plan;plan.epoch=command_epoch_;plan.anchor_ms=h.anchor+h.index*T;plan.period_ms=(uint16_t)T;plan.on_ms=h.on_ms;plan.on_us=(int16_t)us;plan.neutral_us=(int16_t)s_.neutral_us;plan.lease_ms=(uint16_t)lease;plan.direction=dir;
  bool ok=lease&&act_.trackingPublish(plan,now);
  if(stop_pending_.load(std::memory_order_seq_cst)||command_epoch_!=inputEpoch()||storage_hold_.load()||recovery_hold_.load()||
     maintenance_.load()||pairing_hold_.load()||qualification_hold_.load()){act_.controlRevoke();ok=false;}
  if(ok){
    const uint32_t phase=(now-plan.anchor_ms)%T;int selected=phase<h.on_ms?us:(int)s_.neutral_us;uint8_t kind=phase<h.on_ms?1:0;
    act_.normalSelected(&selected,&kind);servo_us_.store(selected);
    const int8_t actual=selected&&selected!=(int)s_.neutral_us?((selected>(int)s_.neutral_us)!=s_.invert_dir?1:-1):0;
    if(actual&&actual!=move_dir_){pulse_tripped_=false;last_pulse_dir_=actual;last_pulse_start_=now;last_pulse_active_=true;if(!PC_CORE_MINIMAL&&kind==1)ep_.onPulseApplied(actual>0?Dir::Open:Dir::Close);}
    if(!actual&&move_dir_){last_pulse_active_=false;last_pulse_end_=now;}
    move_dir_=actual;ctl_=C_PULSE;seg_start_=now;pulse_len_ms_=lease;
    // pulse_start_ is the correction EPISODE anchor, not each micro ON edge.
    pulse_start_=h.anchor;move_edge_=now;
  } else {servo_us_.store(0);move_dir_=0;ctl_=C_WAIT;}
  gateRelease();
}
// ---------------------------------------------------------------- 스냅샷
void Engine::getSnapshot(Snapshot* o, uint32_t now) const {
  o->now_ms = now;
  o->state = state_;
  o->source = source_;
  o->fault = fault_;
  o->last_stop = last_stop_;
  float pa = 0.0f;
  const bool gok = p_have_ && gaugeOf(p_, &pa);
  o->pressure_valid = pressureUsable(now);
  o->pressure_mmh2o = gok ? pa / kPaPerMmH2O : 0.0f;
  o->target_mmh2o = (state_ == RunState::Run) ? target_ : manual_target_;
  o->pipe_abs_pa = p_have_ ? p_.pipe_abs_pa : 0.0f;
  o->pressure_age_ms = p_have_ ? sampleAge(now, p_.t_ms) : 0xFFFFFFFFu;
  o->zero_valid = p_have_ ? zeroOk(p_) : s_.zero_valid;
  o->atm_sensor = p_have_ && p_.atm_valid;
  const CurrentQual q = c_have_ ? currentQualOf(c_, s_) : CurrentQual::Invalid;
  o->cur_qual = q;
  o->cur_valid = c_have_ && q != CurrentQual::Invalid;
  o->current_ma = o->cur_valid ? currentMa(c_.pin_mv, s_) : 0.0f;
  o->cur_pin_mv = c_have_ ? c_.pin_mv : 0.0f;
  o->cur_age_ms = c_have_ ? sampleAge(now, c_.t_ms) : 0xFFFFFFFFu;
  o->trip_ma = s_.trip_ma;
  o->trip_open_blocked = ep_.blocked(Dir::Open);
  o->trip_close_blocked = ep_.blocked(Dir::Close);
  o->trips_open = ep_.trips(Dir::Open);
  o->trips_close = ep_.trips(Dir::Close);
  o->prot_open = ep_.protects(Dir::Open);
  o->prot_close = ep_.protects(Dir::Close);
  o->peak_ma = ep_.peakMa();
  o->output_enabled = out_en_;
  const int us = servo_us_.load(std::memory_order_relaxed);
  o->servo_attached = us != 0;
  o->servo_us = (int16_t)us;
  o->move_dir = move_dir_;
  o->out_obs = out_have_;   // R22E: latest output evidence summary (register / on-chip pad input)
  o->out_cfg_ok = out_have_ && out_last_.cfg_ok;
  o->out_armed = out_have_ && out_last_.armed;
  o->out_rises = out_have_ ? out_last_.rises : 0;
  o->out_w_us = out_have_ ? out_last_.w_last_us : 0;
  o->out_period_us = out_have_ ? out_last_.period_us : 0;
  o->phase = phase_;
  if (phase_ == ProgPhase::Delay) {
    const uint32_t el = elapsedMs(now, run_start_ms_);
    const uint32_t left = prog_delay_ms_ > el ? prog_delay_ms_ - el : 0;
    o->delay_left_ds = (left + 99) / 100;
    o->elapsed_ds = 0;
  } else {
    o->delay_left_ds = 0;
    o->elapsed_ds = elapsed_ms_ / 100;
  }
  o->duration_ds = prog_dur_ms_ / 100;
  o->target_requested = req_target_; o->target_effective = eff_target_; o->warn_saturated = warn_sat_;   // R22J
  o->prog_life = progLife(); o->prog_serial = prog_serial_;   // R22J142
  // R22J171: the selected mode's saved tuple (provenance and quality); a provisional controller is reported by the fields above
  const bool tuned = validSpeedTuple(s_.spd);
  o->model_src = tuned ? s_.spd_src : (uint8_t)kMsNone; o->model_q = tuned ? s_.spd_q : 0;
  o->valve = direct_;   // Main113
  o->backoff = bo_st_; o->refs_open = ep_.refs(Dir::Open); o->refs_close = ep_.refs(Dir::Close);   // Main116
}
}  // namespace pc
