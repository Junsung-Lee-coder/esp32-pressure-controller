// pc_app.cpp -- see pc_app.h
#include "pc_app.h"
#include "pc_pair_accept.h"
#include "pc_profile.h"
#include "pc_slot.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace pc {

static inline bool fin(float v) { return v == v && v - v == 0.0f; }

// "name" / "sub/name" / "/sub/name" (+ 선택적 ".pcp") -> dir, name. 각 버퍼는 kNameMax+1.
static bool splitPath(const char* path, char* dir, char* name) {
  if (!path) return false;
  const char* p = path;
  if (*p == '/') p++;
  const char* slash = strchr(p, '/');
  const char* base = p;
  size_t dl = 0;
  if (slash) {
    dl = (size_t)(slash - p);
    base = slash + 1;
    if (strchr(base, '/')) return false;
  }
  size_t bl = strlen(base);
  if (bl > 4 && strcmp(base + bl - 4, ".pcp") == 0) bl -= 4;
  if (dl > (size_t)kNameMax || bl == 0 || bl > (size_t)kNameMax) return false;
  memcpy(dir, p, dl); dir[dl] = 0;
  memcpy(name, base, bl); name[bl] = 0;
  return true;
}

static bool extraSettingsChecks(const Settings& s) {      // settingsInRange 에 더해 제어 안전상 필수인 교차 조건
  return s.pulse_us >= 1 && s.pulse_max_ms >= 1 && s.pulse_min_ms <= s.pulse_max_ms && s.jog_max_ms >= 1 &&
         s.settle_ms <= 60000 && fin(s.trip_ma) && s.trip_ma > 0.0f && fin(s.deadband_mmh2o) && s.deadband_mmh2o >= 0.0f;
}

// R22J171: provenance after an explicit settings write (GUI Settings Save, Console set, reset); the caller's draft never sets it.
// An actual change of a mode's PID coefficients (kp/ki/kd, or enabling the tuple) makes that mode's tuple user-configured (quality cleared:
// no LIMITED warning, and no identification claim); every other write keeps the saved provenance and quality of each mode (a cancelled /
// no-op / unrelated save, or the other mode's edit, never clears or relabels it). A start offset the write changes becomes configured
// evidence; an emptied tuple (reset, context change) keeps none.
static void writeProvenance(const Settings& old, Settings* ns) {
  const bool speed_model=ns->spd.gain!=old.spd.gain||ns->spd.tau_s!=old.spd.tau_s||ns->spd.dead_s!=old.spd.dead_s||
                         ns->spd.open_us!=old.spd.open_us||ns->spd.close_us!=old.spd.close_us;
  if (!ns->spd.valid) { ns->spd_src = kMsNone; ns->spd_q = 0; }
  else if (!old.spd.valid || (!speed_model && (ns->spd.kp != old.spd.kp || ns->spd.ki != old.spd.ki || ns->spd.kd != old.spd.kd))) { ns->spd_src = kMsUser; ns->spd_q = 0; }
  else { ns->spd_src = old.spd_src; ns->spd_q = old.spd_q; }
  // R322: model coefficients / offsets edited by hand are not the validated measured dynamics used by jamPressureCheck.
  // Keep the saved source/quality warning (6178 remains 6178); mark origin as limited so reverse stays withheld, ordinary PID retained.
  if (ns->spd.valid && speed_model) ns->spd.model_origin = 2;
  const SpeedConfig& n = ns->spd;
  const bool empty = !n.valid && n.kp == 0 && n.ki == 0 && n.kd == 0 && n.gain == 0 && n.tau_s == 0 && n.dead_s == 0 && n.open_us == 0 && n.close_us == 0;
  uint8_t o[2];
  for (int k = 0; k < 2; ++k) {
    const uint16_t now = k ? n.close_us : n.open_us, was = k ? old.spd.close_us : old.spd.open_us;
    o[k] = empty ? (uint8_t)kOsNone : (now != was || (n.valid && !old.spd.valid)) ? (uint8_t)kOsConfigured : offSrc(old.spd_off, k);
  }
  ns->spd_off = offPack(o[0], o[1]);
}
static void clearModels(Settings* s) { s->pid = PidConfig(); s->spd = SpeedConfig(); s->pid_src = s->spd_src = kMsNone; s->pid_q = s->spd_q = 0; s->spd_off = 0; }

// Canonical control points are validated before start/save; editor builds never
// resurrect a previous curve after a failed rebuild.
bool App::ensureValid_locked() {
  if (rebuild_failed_ || edit_pending_) { work_.valid = false; return false; }
  work_.valid = validProgramContent(work_,kPressureCeilMmH2O);
  return work_.valid;
}

App::App(Actuator& act, SettingsStore& settings, ProgramStore& programs, pcr::MainLink* link, const Config& cfg)
    : act_(act), settings_store_(settings), programs_(programs), link_(link), cfg_(cfg), eng_(act, cfg.output_enabled) {
  eng_.setClock(cfg.clock,cfg.clock_ctx);
  eng_.qualification().configure(cfg.microclock,cfg.clock_ctx);
  sl_ = cfg.state_lock ? cfg.state_lock : &nolock_;
  ll_ = cfg.link_lock ? cfg.link_lock : &nolock_;
  defaults_used_ = false; settings_busy_ = false; cal_persist_failed_ = false; cal_reject_ = false; seen_epoch_ = 0;
  last_tick_.store(0); armed_.store(false);
  loaded_ = false; dirty_ = false; io_busy_ = false; rebuild_failed_ = false; edit_ctr_ = 0; publishProgram_locked(); cur_dir_[0] = 0; rec_msg_ = "";
  sd_present_ = false;
  remote_ignored_ = 0; remote_auth_rej_ = 0; remote_adv_dropped_ = 0; remote_skipped_ = 0;
  aq_h_ = 0; aq_n_ = 0;
  info_.output_enabled = cfg.output_enabled;
  rstat_.enabled = true;
  resetWork_locked();
  loaded_ = false;
}

uint32_t App::nowMs() { return cfg_.clock ? cfg_.clock(cfg_.clock_ctx) : last_tick_.load(); }

// ---------------------------------------------------------------- 수명
void App::begin() {
  Settings s;
  bool defaults = false;
  const bool ok = settings_store_.load(&s, &defaults);          // 저장소 I/O: 락 밖, 아직 제어가 돌기 전
  if (!ok || !settingsInRange(s) || !extraSettingsChecks(s)) { s = Settings(); defaults = true; }
  migratePressureScale(s);  // read-only projection of selected PCSG + PCRX
  if (!defaults) meta322Refresh_io(s);   // R322: READ the optional sidecar only (no boot migration / init / erase write)
  {
    Guard g(sl_);
    set_ = s;
    defaults_used_ = defaults;
    eng_.begin(nowMs(), set_);                                  // STOPPED + servoUs(0) 외에 아무것도 안 함
    seen_epoch_ = eng_.stopEpoch();
    armed_.store(false);
  }
#if !PC_CORE_MINIMAL
  if (link_) { Guard l(ll_); link_->begin(); }                  // 페어링 레코드 로드만 (이벤트/구동 없음)
#endif
}

void App::tick(uint32_t now_ms) {
  tickControl(now_ms);
#if !PC_CORE_MINIMAL
  if (cfg_.pump_remote_in_tick) tickRemote(now_ms);
#endif
}

void App::tickControl(uint32_t now) {
  last_tick_.store(now);
  QualScope entire(&eng_.qualification(),qAppTick);
  tickControlCore(now);
  tickControlContinuation();
}

// Keep the calibration and engine frame out of the Tune persistence call
// chain, also under the firmware's -Os optimization.
__attribute__((noinline)) void App::tickControlCore(uint32_t now) {
  CalResult cr;
  bool have_cal = false;
  Settings ns,cal_prior;
  {
    struct TimedStateGuard {
      Lock* lock;Qualification& q;uint32_t acquired;
      TimedStateGuard(Lock* l,Qualification& trace):lock(l),q(trace),acquired(0){const uint32_t waiting=q.now();lock->lock();acquired=q.now();q.record(qLockWait,waiting);}
      ~TimedStateGuard(){lock->unlock();q.record(qLockHeld,acquired);} // include the real unlock return, not just its preceding scope
    } g(sl_,eng_.qualification());
    // R22F: the posted pressure samples, in order, before the engine tick (the engine queues each fresh one for RateSettle).
    // The newest sample beyond a full ring is taken first and merged by sequence.
    PressureSample lat;bool have_lat=false;
    if(pl_mid_.load(std::memory_order_acquire)&4u){pl_r_=(uint8_t)(pl_mid_.exchange(pl_r_,std::memory_order_acq_rel)&3u);lat=pl_[pl_r_];have_lat=true;}
    for(;;){const uint32_t h=pq_head_.load(std::memory_order_relaxed);if(h==pq_tail_.load(std::memory_order_acquire))break;
      const PressureSample ps=pq_[h%kPostCap];pq_head_.store(h+1,std::memory_order_release);
      if(have_lat&&(int32_t)(ps.seq-lat.seq)>0){deliverPosted(lat);have_lat=false;}
      deliverPosted(ps);}
    if(have_lat)deliverPosted(lat);
    const uint32_t dropped=pq_drop_.load(std::memory_order_acquire);
    if(dropped!=pq_seen_drop_){eng_.pressureObservationLost();pq_seen_drop_=dropped;}
#if PC_CORE_MINIMAL
    const uint32_t prior_retreat=eng_.retreatSerial();
#endif
    now=nowMs();last_tick_.store(now);eng_.tick(now);
#if PC_CORE_MINIMAL
    // A request accepted into a reservation before the hit must not run on
    // the new stopped epoch, even if admission of the retreat itself failed.
    if(pend_.kind&&(eng_.backoffActive()||eng_.retreatSerial()!=prior_retreat)){
      pend_=Pend();pend_last_=kPrStopped;
    }
#endif
    if(settings_projection_pending_&&!settings_busy_&&!settings_unknown_&&eng_.state()==RunState::Stopped&&eng_.setSettings(set_))settings_projection_pending_=false;
    const uint32_t ep = eng_.stopEpoch();
    if (ep != seen_epoch_) { seen_epoch_ = ep; armed_.store(false);
      Snapshot terminal;eng_.getSnapshot(&terminal,now);
      // R22J142: the natural-end hold (prog_life end hold) keeps the open run screen's remote permission like the former completed state
      if(!(terminal.phase==ProgPhase::Done&&(terminal.last_stop==StopReason::Complete||terminal.prog_life==kPlEndHold)))view_permit_.store(false);
    }   // 정지/완료/오류 -> 리모컨 무장 해제
    Snapshot s;
    eng_.getSnapshot(&s, now);
    if((s.phase==ProgPhase::Running||(s.phase==ProgPhase::Done&&!run_trace_done_))&&s.pressure_valid&&s.duration_ds){
      unsigned col=(unsigned)((uint64_t)s.elapsed_ds*303/s.duration_ds);if(col>303)col=303;
      run_trace_[col]=s.pressure_mmh2o;run_trace_valid_[col]=true;
    }
    if(s.phase==ProgPhase::Done)run_trace_done_=true;
    hist_.tick(now, s.pressure_mmh2o, s.target_mmh2o, s.pressure_valid);
#if !PC_CORE_MINIMAL
    rec_.tick(now, s.pressure_valid, s.pressure_mmh2o);
#endif
    if (!settings_busy_ && !settings_unknown_ && eng_.takeCalResult(&cr) && eng_.calResultMatches(cr)) {
      ns = set_;
      if (cr.kind == CalKind::PressureZero) { ns.zero_offset_pa = cr.value; ns.zero_valid = true; clearModels(&ns); }   // R22J171: with their provenance
      else if (cr.kind == CalKind::CurrentZero) { ns.cur_zero_mv = cr.value; ns.cur_zero_acquired = true; }
      if (settingsInRange(ns) && eng_.calResultMatches(cr)) {
        have_cal = true;cal_prior=set_;eng_.storageHold(true);
        settings_busy_ = true;                                  // 저장 중에는 시작/조그/설정 변경을 막는다
      } else if (eng_.calResultMatches(cr)) {
        cal_reject_ = true;                                     // 허용 범위 밖 영점: 적용/저장하지 않는다 (센서/배선 확인)
      }
    }
  }
  if (have_cal) {
    struct Context{App* app;CalResult result;};Context context={this,cr};
    auto permit=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);return c->app->eng_.calResultMatches(c->result)&&c->app->eng_.storageHeld();};
    auto admit=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);return c->app->eng_.calResultMatches(c->result)&&c->app->eng_.admitSettingsCommit(c->result.epoch);};
    const SettingsSaveResult result=settings_store_.savePidResult(&ns,cal_prior,permit,admit,&context);
 if(result.saved())meta322Carry_io(cal_prior,ns);
 else if(result.selection==SettingsSelection::Committed)meta322Refresh_io(ns);   // core committed but no metadata claim
    Guard g(sl_);settings_result_=result;settings_unknown_=result.selection==SettingsSelection::Unknown;
    if(result.selection==SettingsSelection::Committed)publishSettings_locked(ns);
    else if(result.selection==SettingsSelection::Prior)publishSettings_locked(cal_prior);
    cal_persist_failed_=!result.saved();
    settings_busy_=false;eng_.storageHold(settings_unknown_);
  }
}

__attribute__((noinline)) bool App::pendingStorageContext(uint32_t& epoch, uint32_t& id) {
  Guard g(sl_);
  Snapshot snap;
  fillSnapshot_locked(&snap,nowMs());
  const bool initial=pend_.kind&&pendingRecordMatches(pend_.id)&&!settings_busy_&&!eng_.storageHeld()&&snap.state==RunState::Stopped&&!snap.servo_attached;
  epoch=inputEpoch();id=pend_.id;
  return initial;
}

__attribute__((noinline)) void App::tickControlContinuation() {
  // Explicit-save contract: App tick NEVER autosaves tune results and NEVER
  // performs implicit pre-probe storage writes. Only explicit Save (applyAutotuneAt)
  // applies and persists a valid new tune candidate.
  { Guard g(sl_); pendTick_locked(nowMs()); }   // R22J: accepted waiting requests
}

void App::onPressure(const PressureSample& s) { Guard g(sl_); eng_.onPressure(s); }
void App::postPressure(const PressureSample& s) {   // R22F: producer side; no lock
  const uint32_t t = pq_tail_.load(std::memory_order_relaxed), h = pq_head_.load(std::memory_order_acquire);
  if (t - h >= kPostCap) {   // full: publish it as the newest; an unread one it replaces is lost
    pl_[pl_w_] = s;
    const uint8_t prev = pl_mid_.exchange((uint8_t)(pl_w_ | 4u), std::memory_order_acq_rel);
    pl_w_ = (uint8_t)(prev & 3u);
    if (prev & 4u) pq_drop_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  pq_[t % kPostCap] = s; pq_tail_.store(t + 1, std::memory_order_release);
}
void App::deliverPosted(const PressureSample& s) {   // R22F: consumer side, under the state lock
  if (pq_have_last_ && (int32_t)(s.seq - pq_last_seq_) <= 0) { pq_drop_.fetch_add(1, std::memory_order_relaxed); return; }   // late newest-slot sample
  pq_last_seq_ = s.seq; pq_have_last_ = true; eng_.onPressure(s);
}
bool App::tryGetSettings(Settings* out) { if (!sl_->tryLock()) return false; *out = set_; sl_->unlock(); return true; }
void App::onCurrent(const CurrentSample& s) { Guard g(sl_); eng_.onCurrent(s); }
void App::setSdPresent(bool p) { Guard g(sl_); sd_present_ = p; }
void App::setInfo(const InfoStatus& i) { Guard g(sl_); info_ = i; }

// ---------------------------------------------------------------- 읽기
void App::fillSnapshot_locked(Snapshot* o, uint32_t now) {
  *o = Snapshot();
  eng_.getSnapshot(o, now);
  o->program_loaded = loaded_;
  strncpy(o->program_name, work_.meta.name, kNameMax);
  o->program_name[kNameMax] = 0;
  if (loaded_ && o->phase == ProgPhase::None && o->state == RunState::Stopped) o->phase = ProgPhase::Ready;
  if (loaded_ && (o->phase == ProgPhase::Ready)) o->duration_ds = work_.meta.duration_ds;
  o->recording = rec_.active();
  o->rec_elapsed_ds = rec_.elapsedDs();
  o->rec_max_ds = Recorder::maxDs();
  o->sd_present = sd_present_;
  o->remote_paired = rstat_.paired;
  o->pend_kind = pend_.kind; o->pend_why = pend_.why; o->pend_last = pend_last_;   // R22J
  o->remote_armed = armed_.load();
  o->pairing_open = rstat_.window_open;
}

void App::getSnapshot(Snapshot* out) { Guard g(sl_); fillSnapshot_locked(out, nowMs()); }
bool App::setStartPolicy(const StartPolicy& p) { Guard g(sl_); return eng_.setStartPolicy(p); }   // Main115
StartPolicy App::startPolicy() { Guard g(sl_); return eng_.startPolicy(); }
void App::getSettings(Settings* out) { Guard g(sl_); *out = set_; }
void App::getRemote(RemoteStatus* out) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  *out = RemoteStatus();
  out->enabled = false;
  return;
#else
  Guard g(sl_);
  if (cfg_.external_remote && rstat_.window_open && ((PC_CORE_MINIMAL && external_pair_stops_!=stopRequests()) || (int32_t)(nowMs()-external_pair_until_)>=0)) { rstat_.window_open=false;eng_.pairingHold(false); }
  // External remote: the remaining time is the actual Main deadline of the open window (was the fixed 60 set at the opening).
  if (cfg_.external_remote) rstat_.window_left_s = rstat_.window_open ? (uint32_t)((external_pair_until_ - nowMs() + 999u) / 1000u) : 0u;
  *out = rstat_;
  out->armed = armed_.load();
  out->enabled = set_.remote_enabled;
#endif
}
void App::getCal(CalStatus* out) {
  Guard g(sl_);
  *out = eng_.cal();
  if (cal_reject_ && out->phase == CalPhase::Done) { out->phase = CalPhase::Failed; out->msg = "영점 값이 허용 범위 밖: 적용하지 않음 (센서/배선 확인)"; }
  else if (cal_persist_failed_ && out->phase == CalPhase::Done) out->msg = "영점 저장 실패 · 저장 상태 확인 필요";
}
void App::getInfo(InfoStatus* out) {
  const uint32_t now = nowMs();
  Guard g(sl_);
  *out = info_;
  out->output_enabled = cfg_.output_enabled;
  out->uptime_s = now / 1000u;
  out->settings_default_used = defaults_used_;
}
void App::getDiag(AppDiag* o) {
  Guard g(sl_);
  o->stop_requests = eng_.stopRequests();
  o->high_detached = eng_.highDetached();
  o->cur_dropped = eng_.currentDropped();
  o->refused_blocked = eng_.pressureRefusedBlocked();
  o->remote_ignored = remote_ignored_;
  o->remote_auth_rejected = remote_auth_rej_;
  o->remote_adv_dropped = remote_adv_dropped_;
  o->remote_skipped_ticks = remote_skipped_;
  o->stop_epoch = eng_.stopEpoch();
  o->settings_busy = settings_busy_;
  o->io_busy = io_busy_;
}
void App::getTuneDiag(TuneDiag* o) { Guard g(sl_); eng_.fillTuneDiag(o); }
Engine::AlignLadderDiag App::alignLadderDiag() { Guard g(sl_); return eng_.alignLadderDiag(); }
void App::getTraceInfo(TuneTraceInfo* o) { Guard g(sl_); eng_.fillTraceInfo(o); }
void App::getTracePage(int dir, bool bind, uint32_t run, uint32_t off, TuneTracePage* o) { Guard g(sl_); eng_.fillTracePage(dir, bind, run, off, o); }
void App::getRatePage(int page, RatePage* o) { Guard g(sl_); eng_.fillRatePage(page, o); }
void App::getCurrentTraceInfo(CurrentTraceInfo* o) { Guard g(sl_); eng_.currentTrace().info(o); }                  // Main115 MG90 follow-up
void App::getCurrentTracePage(uint16_t page, CurrentTracePage* o) { Guard g(sl_); eng_.currentTrace().page(page, o); }
void App::getCurrentNoise(CurrentNoiseInfo* o) { Guard g(sl_); eng_.currentNoise(o); o->read_ms = nowMs(); }   // Main115 LPF delta
void App::getVgPage(VgPage* o, int page) { Guard g(sl_); eng_.fillVgPage(o, page); }
bool App::attachTraceStorage(TuneTrace* mem) { Guard g(sl_); return eng_.attachTraceStorage(mem); }
bool App::programInfo(ProgInfo* o) {
  Guard g(sl_);
  *o = ProgInfo();
  o->loaded = loaded_;
  o->dirty = dirty_;
  o->valid = loaded_ && work_.valid;
  strncpy(o->name, work_.meta.name, kNameMax);
  o->duration_ds = work_.meta.duration_ds;
  o->delay_ds = work_.meta.delay_ds;
  o->source = work_.meta.source;
  return loaded_;
}

InspectResult App::inspectProgram(uint8_t* pkt, size_t cap, ProgInspect* o) {
  Guard g(sl_);
  *o = ProgInspect();
  if (!loaded_) return InspectResult::NotLoaded;
  if (io_busy_ || settings_busy_ || eng_.storageHeld()) return InspectResult::Busy;
  if (edit_writer_) return InspectResult::EditPending;
  if (rebuild_failed_) return InspectResult::Invalid;
  if (edit_pending_) return InspectResult::EditPending;
  if (!work_.valid || !validProgramContent(work_, kPressureCeilMmH2O)) return InspectResult::Invalid;
  if (encodeProgram(work_, pkt, cap) != kProgramFileSize) return InspectResult::Invalid;
  o->pub = edit_ctr_;
  o->epoch = inputEpoch();
  o->dirty = dirty_;
  o->running = progRunActive_locked();
  o->source = work_.meta.source;
  o->count = work_.count;
  o->duration_ds = work_.meta.duration_ds;
  o->delay_ds = work_.meta.delay_ds;
  strncpy(o->name, work_.meta.name, kNameMax);
  return InspectResult::Ok;
}

const Snapshot& App::snapshot() { getSnapshot(&ui_snap_); return ui_snap_; }
const Settings& App::settings() { getSettings(&ui_set_); return ui_set_; }
int App::historyCount() { Guard g(sl_); return hist_.count(); }
bool App::historySampleAt(int i, float* p, float* t, bool* valid, uint32_t* ms) {
  // The ring can advance on the control task: bind timestamp and values under
  // the SAME lock, never pair two independently indexed ring reads.
  Guard g(sl_);return hist_.timeAt(i,ms) && hist_.at(i,p,t,valid);
}
void App::historyAt(int i, float* p, float* t, bool* v) {
  Guard g(sl_);
  if (!hist_.at(i, p, t, v)) { if (p) *p = 0; if (t) *t = 0; if (v) *v = false; }
}
const InfoStatus& App::info() { getInfo(&ui_info_); return ui_info_; }
const RemoteStatus& App::remote() { getRemote(&ui_remote_); return ui_remote_; }
const CalStatus& App::cal() { getCal(&ui_cal_); return ui_cal_; }
const ProgramData* App::program() { Guard g(sl_);if(!loaded_)return nullptr;ui_program_=work_;return &ui_program_; }
bool App::programDirty() { Guard g(sl_); return loaded_ && dirty_; }

const char* App::faultText(Fault f) {
  switch (f) {
    case Fault::None: return "정상";
    case Fault::PressureSensor: return "압력 센서 오류 (재시도 실패)";
    case Fault::PressureStale: return "압력 센서 응답 없음";
    case Fault::CurrentInvalid: return "전류 센서 값 이상";
    case Fault::CurrentStale: return "전류 센서 응답 없음";
    case Fault::ActuatorLocked: return "구동기 잠김";
    case Fault::Internal: return "내부 오류";
    case Fault::Output: return "PWM 출력 확인 실패";
  }
  return "알 수 없는 오류";
}

// ---------------------------------------------------------------- 정지 / 명령
void App::stop(StopReason why) {
  eng_.qualification().event(qStopDetected,nowMs());
  eng_.requestStop(why);        // lock-free request; the native HAL cuts the pad first
  armed_.store(false);view_permit_.store(false);
}

bool App::ackFault() {
  Guard g(sl_); const bool ok = eng_.ackFault();
  if (ok && pend_.kind) { pend_ = Pend(); pend_last_ = kPrStopped; }   // an acknowledged fault never releases a waiting request
  return ok;
}

bool App::maintenanceEnter() { return maintenanceEnterAt(inputEpoch()); }
bool App::maintenanceEnterAt(uint32_t epoch) {
  Guard g(sl_);
  if(epoch!=inputEpoch())return false;
  Snapshot s; fillSnapshot_locked(&s, nowMs());
  if (recovery_on_ || maintenance_on_.load() || ota_hold_.load() || eng_.storageHeld() || settings_busy_ || io_busy_ ||
      s.state==RunState::Run || s.state==RunState::Jog || s.state==RunState::Cal) return false;
  if(s.servo_attached&&!eng_.detachForService())return false;
  maintenance_on_.store(true); armed_.store(false); rstat_.window_open=false; rstat_.preparing=false;
  eng_.maintenance(true);
  return true;
}
void App::maintenanceExit() {
  // A render reservation is independent of the maintenance lifetime.
  Guard g(sl_); eng_.maintenance(false); armed_.store(false); maintenance_on_.store(false);
}
bool App::storageEnter(uint32_t epoch) {
  Guard g(sl_); Snapshot s; fillSnapshot_locked(&s, nowMs());
  if (epoch != inputEpoch() || eng_.storageHeld() || settings_busy_ || io_busy_ ||
      s.state==RunState::Run || s.state==RunState::Jog || s.state==RunState::Cal) return false;
  if(s.servo_attached&&!eng_.detachForService())return false;
  eng_.storageHold(true);
  if (epoch != inputEpoch()) { eng_.storageHold(false); return false; }
  return true;
}
void App::storageExit() { Guard g(sl_); eng_.storageHold(false); }
bool App::externalPaired(bool paired, uint32_t window_generation) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  (void)paired; (void)window_generation; return false;
#else
  // Final consumer check and window close share the same App lock as PairStart/cancel/expiry.
  // No NVS/SDK work runs under this lock. Old durable recovery is projection-only (generation=0).
  Guard g(sl_);
  if(window_generation){
    if(!rstat_.window_open || rstat_.window_generation!=window_generation ||
       ((PC_CORE_MINIMAL && external_pair_stops_!=stopRequests()) || (int32_t)(nowMs()-external_pair_until_)>=0)) return false;
    rstat_.window_open=false;eng_.pairingHold(false);
  }
  rstat_.paired=paired;
  rstat_.last=paired?PairEvent::Done:PairEvent::Unpaired; armed_.store(false);
  return true;
#endif
}
bool App::admitPairCommit(uint32_t window) {
#if PC_CORE_CONNECTION
  Guard g(sl_);
  if(!window || external_pair_commit_ || !cfg_.external_remote || !rstat_.window_open ||
     rstat_.window_generation!=window || (int32_t)(nowMs()-external_pair_until_)>=0 ||
     maintenance_on_.load() || ota_hold_.load() || !eng_.storageHeld() || eng_.stopPending()) return false;
  // Atomic STOP sequence is the admission edge, after authenticating the final
  // packet, while this exact consent generation and storage hold are owned.
  if(external_pair_stops_!=stopRequests()) return false;
  external_pair_commit_=window;return true;
#else
  (void)window; return false;
#endif
}
bool App::finishPairCommit(uint32_t window, bool committed) {
#if PC_CORE_CONNECTION
  Guard g(sl_);
  if(!window || external_pair_commit_!=window) return false;
  external_pair_commit_=0;
  if(!committed)return false;
  // A later STOP can close the window but cannot undo an admitted durable write.
  if(rstat_.window_generation==window){rstat_.window_open=false;eng_.pairingHold(false);}
  rstat_.paired=true;rstat_.last=PairEvent::Done;armed_.store(false);return true;
#else
  (void)window;(void)committed;return false;
#endif
}
bool App::externalPress(uint32_t epoch, bool persisted) {
#if PC_CORE_MINIMAL
  (void)epoch; (void)persisted; return false;
#else
  uint32_t serial; { Guard g(sl_); serial = eng_.progSerial(); }   // a synchronous caller: the press belongs to the current lifecycle state
  return externalPressAt(epoch, persisted, serial);
#endif
}
bool App::externalPressAt(uint32_t epoch, bool persisted, uint32_t serial) {
#if PC_CORE_MINIMAL && defined(PC_CORE_REMOTE) && PC_CORE_REMOTE
  (void)serial;   // no Program lifecycle in the Core build
  Guard g(sl_); return remoteManualStart_locked(epoch, persisted, nowMs());
#elif PC_CORE_MINIMAL
  (void)epoch; (void)persisted; (void)serial; return false;
#else
  Guard g(sl_); pcr::Event e={}; e.type=pcr::EventType::RemotePress; e.persisted=persisted;
  uint32_t before=rstat_.presses_ok; applyRemoteEvent(e,nowMs(),epoch,serial,true);
  return before!=rstat_.presses_ok;
#endif
}
bool App::remoteLifecycleReadyAt(uint32_t epoch, uint32_t serial) {
#if PC_CORE_MINIMAL
  (void)epoch; (void)serial; return false;
#else
  Guard g(sl_); return lifecyclePress_locked(epoch,serial,true);
#endif
}
bool App::remoteLifecycleStartAt(uint32_t epoch, uint32_t serial) {
#if PC_CORE_MINIMAL
  (void)epoch; (void)serial; return false;
#else
  Guard g(sl_);
  const bool ok=lifecyclePress_locked(epoch,serial,true)&&lifecycleStart_locked(nowMs(),epoch);
  if(ok)rstat_.presses_ok++; else { rstat_.rejected++; remote_ignored_++; }
  return ok;
#endif
}
bool App::renderEnter() {
  Guard g(sl_);Snapshot s;fillSnapshot_locked(&s,nowMs());
  // A goal run (Jog) admits a render only in a detached re-evaluation gap; its next quantum waits for renderExit.
  // R22J171: a continuous speed-mode Run drive (Engine::contDrive) admits it while attached: its fresh renewals continue, every new drive
  // edge waits for renderExit. A native configured-neutral frame is quiet; a directional pulse is not.
  // Main113: a direct valve operation (Engine::directDrive) is admitted the same way: renewals continue, a new edge waits for renderExit.
  if((!eng_.quietOutput()&&!eng_.contDrive()&&!eng_.waveformRender()&&!eng_.directDrive())||(s.state==RunState::Jog&&!eng_.goalActive()&&!eng_.directDrive())||s.state==RunState::Cal||!eng_.renderSafe())return false;
  eng_.renderHold(true);return true;
}
void App::renderExit() { Guard g(sl_);eng_.renderHold(false); }

StartResult App::startManual(float t) {
  return startManualAt(t, inputEpoch());
}
StartResult App::startManualAt(float t, uint32_t epoch) {
  Guard g(sl_);
  return admit_locked(1, t, epoch, nowMs());   // R22J (was: Busy while settings are saved, Engine refusals)
}
SetResult App::setTarget(float t) {
  Guard g(sl_);
  // The GUI edits the accepted Manual request, not only Engine's stopped-page
  // target. Keep its original STOP/storage ownership; never create a new start.
  if (pend_.kind == 1 && pend_.stops == eng_.stopRequests() && !eng_.stopPending()) {
    if (!isfinite(t)) return SetResult::Range;
    pend_.target = t;
    eng_.noteRequest(t, t < 0 ? 0 : (t > set_.target_max_mmh2o ? set_.target_max_mmh2o : t));
    eng_.setTarget(t); // an older Program may still be ending; its target stays owned by that Program
    return SetResult::Ok;
  }
  return eng_.setTarget(t);
}
void App::invalidateTuneReview_locked() {
#if PC_CORE_MINIMAL
  // A newly accepted operation supersedes an unsaved result, even if it
  // ends without motion (e.g. a pressure goal already in range).
  const TuneStatus& t=eng_.tune();
  if(t.phase==TunePhase::Review&&(t.persistence==0||t.persistence==3))eng_.tuneSaveCancelled();
#endif
}
StartResult App::jog(Dir d, uint16_t ms) {
  return jogAt(d, ms, inputEpoch());
}
StartResult App::jogAt(Dir d, uint16_t ms, uint32_t epoch) {
  Guard g(sl_);
  if (settings_busy_) return StartResult::Busy;
  const StartResult r = eng_.jog(d, ms, nowMs(), epoch);
  if(r==StartResult::Ok)invalidateTuneReview_locked();
  if (r == StartResult::Ok && pend_.kind) { pend_ = Pend(); pend_last_ = kPrReplaced; }   // R22J: the newer command supersedes
  return r;
}
StartResult App::goalAt(Dir d, float t, uint32_t drive_ms, uint32_t epoch) {
  Guard g(sl_);
  if (settings_busy_) return StartResult::Busy;
  const StartResult r = eng_.startGoal(d, t, drive_ms, nowMs(), epoch);
  if(r==StartResult::Ok)invalidateTuneReview_locked();
  if (r == StartResult::Ok && pend_.kind) { pend_ = Pend(); pend_last_ = kPrReplaced; }   // R22J: the newer command supersedes
  return r;
}
void App::getGoal(GoalStatus* out) { Guard g(sl_); eng_.goalStatus(out); }
// ---------------------------------------------------------------- Main113 Manual direct valve controls
StartResult App::valveStart_locked(uint8_t kind, Dir d, uint32_t epoch, uint32_t now, uint32_t* id, uint32_t* cmd_epoch) {
  if (settings_busy_ || recovery_on_ || settings_unknown_) return StartResult::Busy;
  if (cfg_.external_remote && (rstat_.window_open || rstat_.preparing)) return StartResult::Busy;   // motor inhibit while a registration is prepared
  if (settings_projection_pending_) {   // as admit_locked: never drive on settings older than the saved ones
    if (!eng_.setSettings(set_)) return StartResult::Busy;
    settings_projection_pending_ = false;
  }
  if (epoch != inputEpoch() || eng_.stopPending()) return StartResult::BadState;   // a request older than a STOP is stale
  // Main116 v4 (F2; owner: "탈출 중에는 화면이나 다른 명령 무시허게 해도 돼. 보호 기능이니 우선적으로 작동해야지."): an earned endpoint escape,
  // pending or driving, is never replaced, duplicated, renewed or queued behind: refused Busy, nothing changes (STOP keeps its priority)
  if (eng_.backoffActive()) return StartResult::Busy;
  // the same full travel again while it runs: nothing restarts, nothing is extended
  if (kind == kDkTravel && eng_.directKind() == kDkTravel && eng_.directDir() == (d == Dir::Open ? 1 : -1)) { if (cmd_epoch) *cmd_epoch = epoch; return StartResult::Ok; }
  const RunState st = eng_.state();
  if (st == RunState::Fault) return StartResult::FaultLatched;
  if (st == RunState::Cal) return StartResult::Busy;
  // the gates that do not depend on the replaced operation first: a refused request leaves the running one untouched
  const StartResult pre = eng_.directCheck(d, now, kind);
  if (pre != StartResult::Ok) return pre;
  const uint32_t stops0 = eng_.stopRequests();
  bool replaced = false;
  if (st == RunState::Run || st == RunState::Jog) { eng_.endForReplacement(now); replaced = true; }   // explicit, StopReason::Replaced
  if (pend_.kind) { pend_ = Pend(); pend_last_ = kPrReplaced; }                                      // a waiting request never starts later
  if (eng_.stopRequests() != stops0 || eng_.stopPending()) return StartResult::BadState;
  // the replacement advanced the owner epoch itself (no STOP request was counted): this request runs in that epoch
  const uint32_t e = replaced ? inputEpoch() : epoch;
  const StartResult r = eng_.startDirect(kind, d, now, e);
  if (r == StartResult::Ok) { invalidateTuneReview_locked(); if (id) *id = eng_.directId(); if (cmd_epoch) *cmd_epoch = e; }
  return r;
}
StartResult App::valveTravelAt(Dir d, uint32_t epoch, uint32_t* cmd_epoch) {
  Guard g(sl_); return valveStart_locked(kDkTravel, d, epoch, nowMs(), nullptr, cmd_epoch);
}
StartResult App::valveEndpoint400OnceAt(Dir d, uint32_t epoch) {
  Guard g(sl_);
  if (epoch != inputEpoch() || eng_.stopPending()) return StartResult::BadState;
  // An experiment cannot take over, queue behind, or edit an existing owner.
  if (pend_.kind || eng_.backoffActive() || settings_busy_ || recovery_on_ || settings_unknown_ ||
      settings_projection_pending_ || io_busy_ || maintenance_on_.load() || ota_hold_.load() ||
      (cfg_.external_remote && (rstat_.window_open || rstat_.preparing))) return StartResult::Busy;
  return eng_.startEndpoint400Once(d, nowMs(), epoch);
}
StartResult App::valveHoldAt(Dir d, uint32_t epoch, uint32_t* id, uint32_t* cmd_epoch) {
  Guard g(sl_); return valveStart_locked(kDkHold, d, epoch, nowMs(), id, cmd_epoch);
}
bool App::valveHoldRenewAt(uint32_t id, uint32_t epoch) { Guard g(sl_); return eng_.renewDirect(id, nowMs(), epoch); }
void App::valveHoldEnd(uint32_t id, bool lost) { Guard g(sl_); eng_.endDirect(id, nowMs(), lost); }
bool App::jogStatus(JogStatus* out) { if (!out) return false; Guard g(sl_); eng_.jogStatus(out); return true; }
bool App::outputEvidence(OutputObs* out) { Guard g(sl_); return eng_.outputEvidence(out); }

StartResult App::startProgram_locked(uint32_t now, uint32_t epoch) {
  return admit_locked(2, 0, epoch, now);   // R22J
}
// ---------------------------------------------------------------- R22J accepted requests (docs/R22J-COMMAND-EXECUTION.md 3)
StartResult App::tryStart_locked(uint8_t kind, float target, uint32_t epoch, uint32_t now, bool first) {
  app_why_ = 0;
  if (kind == 1) return eng_.startManual(target, now, epoch);
  if (kind == 4) {   // R22J142: GUI open alignment: only a published, valid program with no editor / load in flight (a late one is never aligned)
    if (!loaded_ || edit_writer_ || io_busy_ || !ensureValid_locked()) { app_why_ = Engine::kSwOneShot; return StartResult::NoProgram; }
    return eng_.alignProgram(work_, now, epoch);
  }
  if (kind == 2) {
    if (!loaded_ || !ensureValid_locked()) { app_why_ = Engine::kSwProgram; return StartResult::NoProgram; }   // input wait: no program content
    const StartResult r = eng_.startProgram(work_, now, epoch);
    if (r == StartResult::Ok) { memset(run_trace_valid_, 0, sizeof(run_trace_valid_)); run_trace_done_ = false; ++run_generation_; }
    return r;
  }
  return first ? eng_.startAutotune(target, now, epoch) : eng_.startAutotuneQuiet(target, now, epoch);   // the first attempt keeps the R10 request record
}
bool App::waitOn_locked(StartResult r, uint32_t epoch, uint32_t now) {
  (void)r;
  const uint8_t w = app_why_ ? app_why_ : eng_.lastStartWhy();
  if (pend_.kind == 4 && (w == Engine::kSwRunning || w == Engine::kSwProgram)) return false;   // R22J142: an alignment never replaces a run or waits for content
  switch (w) {
    case Engine::kSwHold: pend_.why = kPwReservation; return true;
    case Engine::kSwSensor: pend_.why = kPwSensor; return true;
    case Engine::kSwCurrentTrip: pend_.why = kPwCurrent; return true;
    case Engine::kSwActuatorRest: pend_.why = kPwActuatorRest; return true;
    case Engine::kSwEndpoint: pend_.why = kPwEndpoint; return true;
    case Engine::kSwProgram: pend_.why = kPwProgram; return true;
    case Engine::kSwRunning:
      // a one-shot jog ends by itself; a run / goal / Tune / zero measurement is replaced by the newer accepted request.
      // Main113: so is a direct valve operation (a travel may run up to its watchdog): the newer request never waits behind it.
      if (!(eng_.state() == RunState::Jog && !eng_.goalActive() && !eng_.directActive())) eng_.endForReplacement(now);
      pend_.why = kPwRunEnding; return true;
    default: return false;   // STOP / fault / output / button / target / settings / trace: the refusal stands
  }
}
StartResult App::admit_locked(uint8_t kind, float target, uint32_t epoch, uint32_t now) {
#if PC_CORE_MINIMAL
  if (kind == 2 || kind == 4) return StartResult::BadState;   // program execution/alignment inactive in core variant
#endif
  if (cfg_.external_remote && (rstat_.window_open || rstat_.preparing)) return StartResult::Busy;   // motor inhibit also while a registration is prepared
  if(settings_unknown_)return StartResult::Busy;
  if(settings_projection_pending_){
    if(!eng_.setSettings(set_))return StartResult::Busy;
    settings_projection_pending_=false;
  }
  const uint32_t stops0 = eng_.stopRequests();   // review m1: read BEFORE the check, so a STOP landing during admission revokes the request
  if (epoch != inputEpoch() || eng_.stopPending()) return StartResult::BadState;   // a request older than a STOP is stale
  // Main116 v4 (F2): no Manual / Program / Tune / alignment request replaces or waits behind an earned endpoint escape (pending or
  // driving): refused Busy before any accepted-request slot exists, so nothing starts later
  if (eng_.backoffActive()) return StartResult::Busy;
  if (kind != 2 && kind != 4 && !isfinite(target)) return StartResult::TargetRange;   // no request without a number
  pend_ = Pend();if(++pend_serial_==0)++pend_serial_;pend_.id=pend_serial_;pend_.kind = kind; pend_.target = target; pend_.stops = stops0;
  if (kind != 2 && kind != 4) eng_.noteRequest(target, target < 0 ? 0 : (target > set_.target_max_mmh2o ? set_.target_max_mmh2o : target));
  if (settings_busy_ || recovery_on_) { pend_.why = kPwReservation;
    if (kind == 3) eng_.noteTuneRequest(now, target, StartResult::Pending, kTdReqApp, settings_busy_ ? "settings_busy" : "touch_recovery");
    return StartResult::Pending; }
  const StartResult r = tryStart_locked(kind, target, epoch, now, true);
  if (r == StartResult::Ok) { if(kind!=3)invalidateTuneReview_locked(); pend_ = Pend(); pend_last_ = kPrStarted; return r; }
  if (waitOn_locked(r, epoch, now)) {
    if (kind == 3) eng_.markTunePending();   // the first attempt recorded its stage / reason; the result is pending
    return StartResult::Pending;
  }
  pend_ = Pend();
  return r;   // review n3: nothing waits -> the actual refusal
}
void App::pendTick_locked(uint32_t now) {
  if (!pend_.kind) return;
  if(settings_unknown_){pend_=Pend();pend_last_=kPrRefused;return;}
  if (eng_.stopRequests() != pend_.stops || eng_.stopPending()) { pend_ = Pend(); pend_last_ = kPrStopped; return; }   // revoked
  if (eng_.state() == RunState::Fault) { pend_ = Pend(); pend_last_ = kPrStopped; return; }   // a fault revokes it (no start after the acknowledgement)
  if (settings_busy_ || recovery_on_) { pend_.why = kPwReservation; return; }
  if (pend_.step == 3) return; // initial guarded record is owned by tickControl outside the lock
  if (eng_.state() != RunState::Stopped) { pend_.why = kPwRunEnding; return; }   // retries never cancel or replace a newer command
  const uint32_t epoch = inputEpoch();
  const StartResult r = tryStart_locked(pend_.kind, pend_.target, epoch, now, false);
  if (r == StartResult::Ok) { if(pend_.kind!=3)invalidateTuneReview_locked(); pend_ = Pend(); pend_last_ = kPrStarted; return; }
  if (!waitOn_locked(r, epoch, now)) { pend_ = Pend(); pend_last_ = kPrRefused; }
}
StartResult App::startProgram() {
#if PC_CORE_MINIMAL
  return StartResult::BadState;
#else
  return startProgramAt(inputEpoch());
#endif
}
StartResult App::startProgramAt(uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)epoch; return StartResult::BadState;
#else
  Guard g(sl_); return startProgram_locked(nowMs(), epoch);
#endif
}

StartResult App::startCal(CalKind k) {
  return startCalAt(k, inputEpoch());
}
StartResult App::startCalAt(CalKind k, uint32_t epoch) {
  Guard g(sl_);
  if (settings_busy_) return StartResult::Busy;
  const StartResult r = eng_.startCal(k, nowMs(), epoch);
  if(r==StartResult::Ok)invalidateTuneReview_locked();
  if (r == StartResult::Ok) { cal_reject_ = false; cal_persist_failed_ = false; }
  if (r == StartResult::Ok && pend_.kind) { pend_ = Pend(); pend_last_ = kPrReplaced; }   // R22J: the newer command supersedes
  return r;
}
void App::cancelCal() { Guard g(sl_); eng_.cancelCal(); }

void App::setRemoteArmed(bool a) {
#if PC_CORE_MINIMAL
  (void)a; armed_.store(false); return;
#else
  Guard g(sl_);
  if (maintenance_on_.load()) { armed_.store(false); return; }
  if (!a) { armed_.store(false); return; }
  if ((link_ || cfg_.external_remote) && rstat_.paired && set_.remote_enabled && !rstat_.window_open && !rstat_.preparing) armed_.store(true);
#endif
}

// ---------------------------------------------------------------- 설정
TuneStatus App::tune(){Guard g(sl_);return eng_.tune();}
bool App::prepareTuneRecordAt(uint32_t epoch,uint32_t pending_id){
 // Implicit pre-probe storage writes are retired: starting Auto-Tune never mutates
 // on-device settings so failure/cancel always preserves prior settings unchanged.
 (void)epoch;(void)pending_id;
 return true;
}
StartResult App::startAutotuneAt(float target,uint32_t epoch){
 Guard g(sl_);
 armed_.store(false);
 return admit_locked(3,target,epoch,nowMs());
}
SetResult App::applyAutotuneAt(uint32_t epoch){
 uint32_t run;{Guard g(sl_);run=eng_.tuneRunId();}
 return applyAutotuneResultAt(epoch,run);
}
SetResult App::applyAutotuneResultAt(uint32_t epoch,uint32_t run){
   Settings ns,prior;ModelMeta322 run_meta;uint8_t meta_mode=1;bool retained=false;   // R322
 {Guard g(sl_);Snapshot snap;fillSnapshot_locked(&snap,nowMs());
  const TuneStatus& t=eng_.tune();
  const bool new_gains=t.coeff_src!=kMsNone&&t.coeff_src!=kMsInitial&&t.coeff_src!=kMsRetained&&(!(t.quality&kTqNoModel)||t.low_confidence);
  const bool unsaved=(t.persistence==0||t.persistence==3);
  const bool fresh=new_gains&&unsaved&&validSpeedTuple(t.spd_candidate)&&set_.generation==t.generation&&
                   set_.spd_period_ms==t.period_ms&&pressurePwmMax(set_)==t.max_us;
  if(settings_unknown_||pend_.kind||!run||run!=eng_.tuneRunId()||epoch!=t.result_epoch||epoch!=inputEpoch()||eng_.stopPending()||t.phase!=TunePhase::Review||!fresh||settings_busy_||eng_.storageHeld()||io_busy_||!eng_.quietOutput()||snap.state!=RunState::Stopped)return SetResult::Busy;
  // Explicit Apply saves a LIMITED candidate through the same guarded
  // journal/readback/generation path as a complete one . The tuple is the identified one, unchanged;
  // its quality bits (kTqLimited and the causes) are saved with it as identified provenance, so the warning survives reboot.
  prior=set_;ns=set_;run_meta=t.meta322;retained=t.coeff_src==kMsRetained;
  ns.spd=t.spd_candidate;ns.spd_src=t.coeff_src;ns.spd_q=t.quality;ns.spd_off=t.off_src;
  if(!settingsInRange(ns))return SetResult::Range;
  if(snap.servo_attached&&!eng_.detachForService())return SetResult::Busy;
  settings_busy_=true;eng_.storageHold(true);
 }
 struct Context{App* app;uint32_t epoch,run,generation;};Context context={this,epoch,run,prior.generation};
 auto permitted=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);const TuneStatus& t=c->app->eng_.tune();return !c->app->pend_.kind&&c->run==c->app->eng_.tuneRunId()&&c->epoch==t.result_epoch&&c->generation==t.generation&&c->epoch==c->app->inputEpoch()&&!c->app->eng_.stopPending()&&c->app->eng_.storageHeld()&&c->app->eng_.state()==RunState::Stopped&&t.phase==TunePhase::Review;};
 auto admit=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);const TuneStatus& t=c->app->eng_.tune();return !c->app->pend_.kind&&c->run==c->app->eng_.tuneRunId()&&c->epoch==t.result_epoch&&c->generation==t.generation&&t.phase==TunePhase::Review&&c->app->eng_.admitSettingsCommit(c->epoch);};
 const SettingsSaveResult result=settings_store_.savePidResult(&ns,prior,permitted,admit,&context);
 if(result.saved())meta322Carry_io(prior,ns,meta_mode);
 else if(result.selection==SettingsSelection::Committed)meta322Refresh_io(ns);   // core committed but no metadata claim
 if(result.saved())meta322Bind_io(prior,ns,meta_mode,&run_meta,0,retained);   // R322: this run's measured metadata, after the core
 {Guard g(sl_);settings_result_=result;settings_unknown_=result.selection==SettingsSelection::Unknown;
  if(result.selection==SettingsSelection::Committed)publishSettings_locked(ns);
  // Never let an old completion label a foreign Tune/result context.
  if(eng_.tuneRunId()==run&&eng_.tune().result_epoch==epoch&&eng_.tune().generation==prior.generation){
   const bool stopped=epoch!=inputEpoch()||eng_.stopPending();
   if(!result.io_error&&!result.admitted&&result.selection==SettingsSelection::Prior)eng_.tuneSaveCancelled();
   else eng_.tuneStorageOutcome(result.saved()?2:(settings_unknown_?4:(result.selection==SettingsSelection::Committed?5:3)),stopped);
  }
  settings_busy_=false;eng_.storageHold(settings_unknown_);
 }
 return result.saved()?SetResult::Ok:(!result.io_error&&!result.admitted&&result.selection==SettingsSelection::Prior?SetResult::Busy:SetResult::Io);
}
bool App::touchRecoveryEnter(){
 Guard g(sl_);Snapshot snap;fillSnapshot_locked(&snap,nowMs());
 if(recovery_on_||settings_busy_||eng_.storageHeld()||snap.state!=RunState::Stopped)return false;
 if(snap.servo_attached&&!eng_.detachForService())return false;
 recovery_on_=true;armed_.store(false);eng_.recoveryHold(true);eng_.requestStop(StopReason::Calibration);eng_.tick(nowMs());return true;
}
void App::touchRecoveryExit(){Guard g(sl_);eng_.requestStop(StopReason::Calibration);eng_.recoveryHold(false);recovery_on_=false;armed_.store(false);}
void App::remoteView(bool on, float shown_target){
#if PC_CORE_MINIMAL && defined(PC_CORE_REMOTE) && PC_CORE_REMOTE
 // Core build: the UI reports the open Manual screen and the target it shows (the only screen whose shown target a remote START
 // may run, with its STOP). remoteManualStart_locked compares that shown target with the Engine's Manual target under this lock.
 Guard g(sl_); manual_view_target_ = on ? shown_target : NAN; manual_view_.store(on);
#else
 (void)shown_target; programView(on);
#endif
}
void App::programView(bool on){
#if PC_CORE_MINIMAL && defined(PC_CORE_REMOTE) && PC_CORE_REMOTE
 view_open_.store(false); view_permit_.store(false); armed_.store(false); manual_view_.store(false);   // Core: no Program view
#elif PC_CORE_MINIMAL
 (void)on; view_open_.store(false); view_permit_.store(false); armed_.store(false);
#else
 Guard g(sl_);view_open_.store(on);view_permit_.store(on);if(!on){armed_.store(false);}
#endif
}
// R22J142: explicit GUI program open -> alignment request (pending kind 4: data waits), never a clock.
StartResult App::alignProgramAt(uint32_t epoch){
#if PC_CORE_MINIMAL
 (void)epoch; return StartResult::BadState;
#else
 Guard g(sl_); return admit_locked(4, 0, epoch, nowMs());
#endif
}
bool App::ackProgramDoneAt(uint32_t epoch, uint32_t serial){
#if PC_CORE_MINIMAL
 (void)epoch; (void)serial; return false;
#else
 Guard g(sl_);
 if(epoch!=inputEpoch()||eng_.stopPending()||serial!=eng_.progSerial())return false;   // a touch from another lifecycle state is not an acknowledgement
 return ackDone_locked(nowMs(),epoch);
#endif
}
bool App::ackDone_locked(uint32_t now,uint32_t epoch){
 // re-prepares t = 0 in the same run (Engine kPlRearm, clock 0). The completed run's history stays frozen (no trace reset, no run generation);
 // remote permission and the touch producer arm are separate contracts and are not changed here.
 if(pend_.kind)return false;
 if(eng_.backoffActive())return false;   // Main116 v4 (F2): no phase change of the run while its endpoint escape is pending or driving
 return eng_.ackProgramDone(now,epoch);
}
// START-only remote: the qualified press of the current lifecycle (aligned / re-prepared / natural-end hold) -- the R22J142 remote-Start
// predicate without its persistence flag (each caller supplies that: the legacy link's persisted counter, or the native receiver's RAM
// high-water), plus the states in which that Start could only be refused or queued (no queued start: a registration window, a settings
// write, touch recovery, maintenance or an OTA hold makes the press simply not taken).
bool App::lifecyclePress_locked(uint32_t epoch,uint32_t serial,bool serial_known) const {
 const uint8_t life=eng_.progLife();
 return (life==kPlAlign||life==kPlRearm||life==kPlEndHold)&&eng_.state()==RunState::Run&&epoch==inputEpoch()&&!eng_.stopPending()&&
   serial_known&&serial==eng_.progSerial()&&rstat_.paired&&set_.remote_enabled&&(armed_.load()||(view_open_.load()&&view_permit_.load()))&&
   loaded_&&!pend_.kind&&!settings_busy_&&!recovery_on_&&!maintenance_on_.load()&&!ota_hold_.load()&&!(cfg_.external_remote&&(rstat_.window_open||rstat_.preparing));
}
bool App::lifecycleStart_locked(uint32_t now,uint32_t epoch){
 const uint8_t life=eng_.progLife();StartResult r=StartResult::BadState;
 if(life==kPlAlign||life==kPlRearm){
  r=startProgram_locked(now,epoch);   // the existing Start of the aligned / re-prepared state (its clock, once)
  if(r==StartResult::Pending){pend_=Pend();pend_last_=kPrRefused;r=StartResult::Busy;}   // never a queued start
 }else if(life==kPlEndHold){
  // Latest user contract (remote completion confirm): the natural-end hold's fresh press is the existing GUI 확인 ONLY -- the same
  // ackDone_locked the touch acknowledgement uses (Engine::ackProgramDone: t = 0 re-prepared, same run/output owner, clock 0, new
  // lifecycle serial). It never starts here and nothing is queued: a Start needs a later, separately authenticated press of the
  // re-prepared state (its own counter, received under the new serial). Replaces the former acknowledgement + Start (restartProgram).
  r=ackDone_locked(now,epoch)?StartResult::Ok:StartResult::Busy;
 }
 if(r!=StartResult::Ok){rstat_.last_start_refusal=r;++rstat_.refusal_seq;}
 return r==StartResult::Ok;
}
#if PC_CORE_MINIMAL && defined(PC_CORE_REMOTE) && PC_CORE_REMOTE
// Core remote START: ONE authenticated, durably counted (persisted) fresh Press while stopped starts the ordinary Manual PID Run at
// the Manual target shown on the open Manual screen -- exactly the GUI Start (admit_locked kind 1: settings, STOP epoch, fault,
// sensor, output, endpoint-escape and registration gates). Never while a registration is prepared/open, maintenance / OTA hold,
// touch recovery, a settings write or any waiting request; never a queued start; never at a target this boot did not set (the
// Engine's Manual target is 0 after every boot/update, so no remote START can follow boot, pairing or an update by itself).
bool App::remoteManualStart_locked(uint32_t epoch, bool persisted, uint32_t now) {
  const float t = eng_.manualTarget();
  const bool qualified = persisted && epoch == inputEpoch() && rstat_.paired && set_.remote_enabled && manual_view_.load() &&
      eng_.state() == RunState::Stopped && !eng_.stopPending() && !pend_.kind && !recovery_on_ && !settings_busy_ && !settings_unknown_ &&
      !maintenance_on_.load() && !ota_hold_.load() && !rstat_.window_open && !rstat_.preparing && !external_pair_commit_ &&
      isfinite(t) && t > 0.0f && isfinite(manual_view_target_) && fabsf(t - manual_view_target_) < 0.05f;   // the shown target
  StartResult r = StartResult::BadState;
  if (qualified) {
    r = admit_locked(1, t, epoch, now);
    if (r == StartResult::Pending) { pend_ = Pend(); pend_last_ = kPrRefused; r = StartResult::Busy; }   // never a queued start
    if (r != StartResult::Ok) { rstat_.last_start_refusal = r; ++rstat_.refusal_seq; }
  }
  if (r == StartResult::Ok) { rstat_.presses_ok++; return true; }
  rstat_.rejected++; remote_ignored_++; return false;
}
#endif
bool App::clearExecutionAt(uint32_t epoch){
#if PC_CORE_MINIMAL
 (void)epoch; return false;
#else
 Guard g(sl_);Snapshot snap;fillSnapshot_locked(&snap,nowMs());
 if(epoch!=inputEpoch()||snap.state!=RunState::Stopped||snap.servo_attached||snap.phase!=ProgPhase::Done)return false;
 eng_.clearDone();memset(run_trace_valid_,0,sizeof(run_trace_valid_));run_trace_done_=false;++run_generation_;return true;
#endif
}
uint32_t App::runGeneration(){Guard g(sl_);return run_generation_;}
bool App::runTraceAt(int col,float* p){Guard g(sl_);if(col<0||col>=304||!run_trace_valid_[col])return false;if(p)*p=run_trace_[col];return true;}
FileResult App::createFolder(const char* dir,const char* name){
#if PC_CORE_MINIMAL
 (void)dir;(void)name;return FileResult::Busy;
#else
 {Guard g(sl_);if(io_busy_||edit_writer_||eng_.state()!=RunState::Stopped)return FileResult::Busy;io_busy_=true;}
 FileResult r=programs_.makeFolder(dir,name);{Guard g(sl_);io_busy_=false;}return r;
#endif
}
FileResult App::newProgramName(const char* dir,const char* name){
#if PC_CORE_MINIMAL
 (void)dir;(void)name;return FileResult::Busy;
#else
 {Guard g(sl_);if(io_busy_)return FileResult::Busy;io_busy_=true;}
 FileResult r=programs_.newName(dir,name);{Guard g(sl_);io_busy_=false;}return r;
#endif
}
SetResult App::applySettings(const Settings& in) {
  Settings ns = in,prior;uint32_t epoch=0;
  {Guard g(sl_);
   if (ns.target_max_mmh2o != ns.display_max_mmh2o || ns.target_max_mmh2o < kPressureScaleMinMmH2O) return SetResult::Range;
   // R21A: the speed tuple is measured against the same neutral/direction and pressure reference (not pulse_us).
   if(ns.neutral_us!=set_.neutral_us||ns.invert_dir!=set_.invert_dir||ns.zero_offset_pa!=set_.zero_offset_pa||ns.zero_valid!=set_.zero_valid||ns.pipe_addr!=set_.pipe_addr||ns.atm_addr!=set_.atm_addr)ns.spd=SpeedConfig();
   writeProvenance(set_,&ns);}   // R22J171: against the record the draft's generation names (checked below under the reservation lock)
  if (!settingsInRange(ns) || !extraSettingsChecks(ns)) return SetResult::Range;
  {
    Guard g(sl_);
    const RunState st = eng_.state();
    Snapshot snap;fillSnapshot_locked(&snap,nowMs());
    if (settings_unknown_ || settings_busy_ || eng_.stopPending() || eng_.storageHeld() || !eng_.quietOutput() || st == RunState::Run || st == RunState::Jog || st == RunState::Cal) return SetResult::Busy;
    // The caller's whole-settings snapshot is a versioned draft. Check its token
    // under the SAME lock as the reservation; zero is a real generation at wrap,
    // not an unversioned overwrite escape. Never hold this lock across NVS I/O.
    if (in.generation != set_.generation) return SetResult::Busy;
    if(snap.servo_attached&&!eng_.detachForService())return SetResult::Busy;
    settings_busy_ = true;eng_.storageHold(true);epoch=inputEpoch();
    ns.generation = set_.generation;prior=set_;
  }
  struct Context{App* app;uint32_t epoch;};Context context={this,epoch};
  auto permitted=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);return c->epoch==c->app->inputEpoch()&&!c->app->eng_.stopPending()&&c->app->eng_.storageHeld()&&c->app->eng_.state()==RunState::Stopped;};
  auto admit=[](void* p)->bool{Context* c=static_cast<Context*>(p);Guard g(c->app->sl_);return c->app->eng_.admitSettingsCommit(c->epoch);};
  const SettingsSaveResult result=settings_store_.savePidResult(&ns,prior,permitted,admit,&context);
 if(result.saved())meta322Carry_io(prior,ns);
 else if(result.selection==SettingsSelection::Committed)meta322Refresh_io(ns);   // core committed but no metadata claim
  // R322 (f): an edited model tuple keeps its earlier measured metadata (never relabelled identified or cleared) and gains the
  // manual marker of the edited fields; an emptied tuple (reset / context change) has no metadata entry to carry.
  if(result.saved()){
    const uint8_t mode=1; // archival time metadata is carried, never edited here
    if(modelTupleId322(prior,mode)!=modelTupleId322(ns,mode)){
      const bool now_valid=ns.spd.valid;
      uint8_t mu=0;
      const SpeedConfig &a=prior.spd,&b=ns.spd;
      if(a.gain!=b.gain)mu|=kMuGain;
      if(a.tau_s!=b.tau_s)mu|=kMuTau;
      if(a.dead_s!=b.dead_s)mu|=kMuDead;
      if(a.open_us!=b.open_us||a.close_us!=b.close_us||prior.spd_off!=ns.spd_off)mu|=kMuOffset;
      if(a.kp!=b.kp||a.ki!=b.ki||a.kd!=b.kd)mu|=kMuPid;
      if(now_valid)meta322Bind_io(prior,ns,mode,nullptr,mu,false);
      else meta322Refresh_io(ns);
    }
  }
  Guard g(sl_);settings_result_=result;settings_unknown_=result.selection==SettingsSelection::Unknown;
  if(result.selection==SettingsSelection::Committed)publishSettings_locked(ns);
  settings_busy_=false;eng_.storageHold(settings_unknown_);
  if(result.selection==SettingsSelection::Committed&&!ns.remote_enabled)armed_.store(false);
  return result.saved()?SetResult::Ok:(!result.io_error&&!result.admitted&&result.selection==SettingsSelection::Prior?SetResult::Busy:SetResult::Io);
}

// ---------------------------------------------------------------- R322 model-metadata sidecar (optional; core PCSG v7 unchanged)
void App::meta322Refresh_io(const Settings& core){
  ModelMeta322 m[2];MetaStatus322 st[2];uint8_t ver=0,v=0;
  for(uint8_t k=0;k<2;++k){st[k]=settings_store_.readMeta322(core,k,&m[k],&v);if(v)ver=v;}
  Guard g(sl_);for(int k=0;k<2;++k){meta322_[k]=m[k];meta322_st_[k]=st[k];}meta322_ver_=ver;meta322_gen_=core.generation;
}
void App::meta322Bind_io(const Settings& prior,const Settings& ns,uint8_t mode,const ModelMeta322* run,uint8_t manual_add,bool keep_prior_meas){
  ModelMeta322 pm;bool pv=settings_store_.readMeta322(prior,mode,&pm,nullptr)==MetaStatus322::Valid;
  if(!pv&&modelTupleId322(prior,mode)==modelTupleId322(ns,mode))pv=settings_store_.readMeta322(ns,mode,&pm,nullptr)==MetaStatus322::Valid;
  ModelMeta322 m=run?*run:(pv?pm:ModelMeta322());
  if(keep_prior_meas){m.meas=pv?pm.meas:0;m.manual=pv?pm.manual:0;}
  else if(!run&&!pv){m.end=0;m.meas=0;m.reasons=0;m.manual=0;}   // nothing measured is known about the prior tuple: UNKNOWN end, no bits
  m.manual|=manual_add;
  m.quality=mode==1?ns.spd_q:ns.pid_q;
  settings_store_.writeMeta322(ns,mode,m);   // after the committed core: a failure leaves a detailed mismatch / torn status
  meta322Refresh_io(ns);
}
void App::meta322Carry_io(const Settings& prior,const Settings& ns,uint8_t skip_mode){
  // Snapshot both before any write (entry generations are exact, so writes of one cannot re-authorize another).
  ModelMeta322 m[2];MetaStatus322 st[2];
  for(uint8_t k=0;k<2;++k)st[k]=settings_store_.readMeta322(prior,k,&m[k],nullptr);
  for(uint8_t k=0;k<2;++k)if(k!=skip_mode&&st[k]==MetaStatus322::Valid&&modelTupleId322(prior,k)==modelTupleId322(ns,k))settings_store_.writeMeta322(ns,k,m[k]);
  meta322Refresh_io(ns);
}
bool App::modelMeta(uint8_t mode,ModelMeta322* out,MetaStatus322* status){
  Guard g(sl_);
  if(mode>1){if(out)*out=ModelMeta322();if(status)*status=MetaStatus322::Unknown;return false;}
  const MetaStatus322 st=meta322_st_[mode]==MetaStatus322::Valid&&meta322_gen_!=set_.generation?MetaStatus322::TupleMismatch:meta322_st_[mode];
  if(out)*out=st==MetaStatus322::Valid?meta322_[mode]:ModelMeta322();
  if(status)*status=st;
  return st==MetaStatus322::Valid;
}
uint8_t App::modelMetaVersion() const{Guard g(sl_);return meta322_ver_;}

SetResult App::resetSettingsEx() {
  Settings defaults;
  {Guard g(sl_);defaults.generation=set_.generation;}
  const SetResult result=applySettings(defaults); // explicit reset, still refuses an intervening writer
  if(result==SetResult::Ok)stop(StopReason::User); // revoke pending owners, never resume
  return result;
}
void App::resetSettings() { resetSettingsEx(); }

// ---------------------------------------------------------------- 프로그램 파일
void App::resetWork_locked() {
  work_ = ProgramData();
  work_.valid = false;
  rebuild_failed_ = false;
  edit_pending_ = false;
  loaded_ = true;
  dirty_ = false;
  edit_ctr_++;
  publishProgram_locked();
}

int App::listPrograms(const char* dir, int offset, ProgramEntry* out, int max, int* total) {
#if PC_CORE_MINIMAL
  (void)dir; (void)offset; (void)out; (void)max;
  if (total) *total = 0;
  return 0;
#else
  {
    Guard g(sl_);
    if (io_busy_) { if (total) *total = 0; return 0; }
    io_busy_ = true;
  }
  const int n = programs_.list(dir ? dir : "", offset, out, max, total);
  Guard g(sl_);
  io_busy_ = false;
  return n;
#endif
}

FileResult App::loadProgram(const char* path) {
#if PC_CORE_MINIMAL
  (void)path; return FileResult::Busy;
#else
  char dir[kNameMax + 1], name[kNameMax + 1];
  if (!splitPath(path, dir, name)) return FileResult::BadName;
  {
    Guard g(sl_);
    if (progRunActive_locked() || edit_writer_) return FileResult::Busy; // no publication over an outstanding mutable writer
    if (io_busy_) return FileResult::Busy;
    io_busy_ = true;
  }
  const FileResult r = programs_.load(dir, name, &io_);        // 락 밖: 스테이징 버퍼로 읽음
  Guard g(sl_);
  io_busy_ = false;
  if (r != FileResult::Ok) return r;
  if (progRunActive_locked() || edit_writer_) return FileResult::Busy; // recheck after unlocked I/O
  work_ = io_;
  rebuild_failed_ = false;
  edit_pending_ = false;
  strncpy(work_.meta.name, name, kNameMax);
  work_.meta.name[kNameMax] = 0;
  work_.valid = true;
  loaded_ = true;
  dirty_ = false;
  edit_ctr_++;
  publishProgram_locked();   // R22J176: also for identical bytes and name
  strncpy(cur_dir_, dir, kNameMax);
  cur_dir_[kNameMax] = 0;
  eng_.clearDone();
  return FileResult::Ok;                                       // 열기만: 구동 없음
#endif
}

FileResult App::saveProgram(const char* path, bool overwrite) {
#if PC_CORE_MINIMAL
  (void)path; (void)overwrite; return FileResult::Busy;
#else
  char dir[kNameMax + 1], name[kNameMax + 1];
  if (!splitPath(path, dir, name) || !validName(name)) return FileResult::BadName;
  uint32_t snap_ctr;
  {
    Guard g(sl_);
    if (!loaded_) return FileResult::NotFound;
    if (io_busy_) return FileResult::Busy;
    if (!ensureValid_locked()) return FileResult::Corrupt;
    io_ = work_;
    strncpy(io_.meta.name, name, kNameMax);
    io_.meta.name[kNameMax] = 0;
    const char* why = "";
    if (!validateProgram(io_, set_.target_max_mmh2o, &why)) return FileResult::Corrupt;
    snap_ctr = edit_ctr_;
    io_busy_ = true;
  }
  const FileResult r = programs_.save(io_, dir, overwrite);    // 락 밖 (느린 SD): 이 동안에도 stop()/tick 은 막히지 않는다
  Guard g(sl_);
  io_busy_ = false;
  if (r == FileResult::Ok) {
    strncpy(work_.meta.name, name, kNameMax);
    work_.meta.name[kNameMax] = 0;
    strncpy(cur_dir_, dir, kNameMax);
    cur_dir_[kNameMax] = 0;
    if (edit_ctr_ == snap_ctr) dirty_ = false;                 // 저장 중에 더 편집됐다면 dirty 유지
  }
  return r;
#endif
}

FileResult App::deleteProgram(const char* path) {
#if PC_CORE_MINIMAL
  (void)path; return FileResult::Busy;
#else
  char dir[kNameMax + 1], name[kNameMax + 1];
  if (!splitPath(path, dir, name)) return FileResult::BadName;
  {
    Guard g(sl_);
    if (io_busy_) return FileResult::Busy;
    io_busy_ = true;
  }
  const FileResult r = programs_.remove(dir, name);
  Guard g(sl_);
  io_busy_ = false;
  return r;
#endif
}

ProgramData* App::editProgram() {
#if PC_CORE_MINIMAL
  return nullptr;
#else
  Guard g(sl_);
  if (progRunActive_locked() || edit_writer_ || io_busy_) return nullptr; // acquire one exclusive edit lifetime
  if (!loaded_) resetWork_locked();
  edit_work_=work_;edit_writer_ = true;edit_pending_ = true;
  work_.valid = false;                                       // before mutable pointer escapes the lock
  return &edit_work_;
#endif
}
// R22J176: the writer is taken only if the program is still the one the caller's dialog was opened on: compared under the lock that takes the writer, so a Console load
// between any UI check and this call is refused here, and loadProgram refuses once the writer is held.
ProgramData* App::editProgramChecked(uint32_t expected) {
#if PC_CORE_MINIMAL
  (void)expected; return nullptr;
#else
  Guard g(sl_);
  if (expected == 0 || expected != prog_pub_ || !loaded_) return nullptr;
  if (progRunActive_locked() || edit_writer_ || io_busy_) return nullptr;
  edit_work_=work_;edit_writer_ = true;edit_pending_ = true;
  work_.valid = false;
  return &edit_work_;
#endif
}
uint32_t App::programPublication() { Guard g(sl_); return prog_pub_; }
const ProgramData* App::programViewAt(uint32_t* token) { Guard g(sl_); if (token) *token = prog_pub_; if (!loaded_) return nullptr; ui_program_ = work_; return &ui_program_; }
void App::markEdited() {
  Guard g(sl_);
  if(edit_writer_)work_=edit_work_;
  edit_writer_=false; // caller has completed its final pointer write
  if (!loaded_) return;
  dirty_ = true;
  edit_ctr_++;
  publishProgram_locked();
  // Clock/wave metadata must be rebuilt, even when a field happens to leave
  // canonical pressures unchanged. Recording edits commit their canonical data.
  edit_pending_ = work_.meta.source != 0;
  ensureValid_locked();
}

bool App::rebuildProgram() {
#if PC_CORE_MINIMAL
  return false;
#else
  Guard g(sl_);
  if (progRunActive_locked() || !loaded_) return false;
  if(edit_writer_)work_=edit_work_;
  edit_writer_=false; // direct build is also an explicit editor commit
  publishProgram_locked();   // R22J176: its outcome (valid or not) is a new publication
  bool ok;
  if (work_.meta.source == 1) ok = buildKnotProfile(work_.meta, work_);
  else if (work_.meta.source == 2) ok = buildWave(work_.meta, work_);
  else return false;                                           // 녹화 프로그램은 meta 로 재생성 불가
  ok = ok && validProgramContent(work_,kPressureCeilMmH2O);
  edit_pending_ = !ok;
  work_.valid = ok;
  rebuild_failed_ = !ok;                                       // 실패한 재생성은 이전 제어점을 유효로 되살리지 않는다
  if (ok) { dirty_ = true; edit_ctr_++; }
  return ok;
#endif
}

void App::discardProgram() {
  Guard g(sl_);
  if (progRunActive_locked() || edit_writer_) return;
  loaded_ = false;
  dirty_ = false;
  work_.valid = false;
  rebuild_failed_ = false;
  edit_pending_ = false;
  edit_ctr_++;
  publishProgram_locked();
  eng_.clearDone();
}

// ---------------------------------------------------------------- 녹화
StartResult App::startRecord() {
#if PC_CORE_MINIMAL
  Guard g(sl_);
  rec_msg_ = "기록 기능 비활성";
  return StartResult::BadState;
#else
  Guard g(sl_);
  const uint32_t now = nowMs();
  rec_msg_ = "";
  if(edit_writer_ || recovery_on_ || ota_hold_.load() || maintenance_on_.load())return StartResult::Busy;
  if (rec_.active()) return StartResult::AlreadyRunning;
  switch (eng_.state()) {
    case RunState::Fault: return StartResult::FaultLatched;
    case RunState::Jog: case RunState::Cal: return StartResult::Busy;
    case RunState::Run: if (eng_.source() != RunSource::Manual) return StartResult::BadState; break;
    case RunState::Stopped: break;
  }
  const StartResult pr = eng_.pressureReady(now);
  if (pr != StartResult::Ok) return pr;                       // NoPressure / NoZero
  if (!rec_.start(now)) { rec_msg_ = "녹화 메모리 없음: 녹화 시작으로 재시도"; return StartResult::Busy; }
  return StartResult::Ok;
#endif
}

bool App::recNameFree(const char* dir, char* out, size_t cap) {
  uint8_t used[126];
  memset(used, 0, sizeof(used));
  ProgramEntry page[6];
  int offset = 0, total = 0;
  for (int guard = 0; guard < 400; guard++) {
    const int n = programs_.list(dir, offset, page, 6, &total);
    if (n <= 0) break;
    for (int i = 0; i < n; i++) {
      const char* nm = page[i].name;
      if (page[i].is_dir || strncmp(nm, "REC", 3) != 0) continue;
      int v = 0, digits = 0;
      const char* q = nm + 3;
      while (*q >= '0' && *q <= '9' && digits < 4) { v = v * 10 + (*q - '0'); q++; digits++; }
      if (digits == 0 || *q != 0 || v < 1 || v > 999) continue;
      used[v >> 3] = (uint8_t)(used[v >> 3] | (1u << (v & 7)));
    }
    offset += n;
    if (offset >= total) break;
  }
  for (int v = 1; v <= 999; v++) {
    if (!(used[v >> 3] & (1u << (v & 7)))) { snprintf(out, cap, "REC%03d", v); return true; }
  }
  return false;
}

bool App::stopRecord() {
#if PC_CORE_MINIMAL
  Guard g(sl_);
  rec_msg_ = "기록 기능 비활성";
  return false;
#else
  char dir[kNameMax + 1], name[kNameMax + 1];
  {
    Guard g(sl_);
    if (!rec_.active()) { rec_msg_ = "녹화 중이 아님"; return false; }
    if (progRunActive_locked() || edit_writer_) { rec_msg_ = "실행/편집 중에는 저장할 수 없음 (녹화는 유지됨)"; return false; }
    strncpy(dir, cur_dir_, kNameMax);
    dir[kNameMax] = 0;
  }
  if (!recNameFree(dir, name, sizeof(name))) {                 // 락 밖: SD 목록 조회
    Guard g(sl_);
    rec_msg_ = "REC001..REC999 이름이 모두 사용 중 (녹화는 유지됨)";
    return false;
  }
  Guard g(sl_);
  if (!rec_.active() || progRunActive_locked() || edit_writer_) { rec_msg_ = "녹화 상태가 바뀌어 저장하지 못함"; return false; }
  const Recorder::Result r = rec_.finish(set_.target_max_mmh2o, work_);   // 실패 시 데이터 폐기, work_ 는 변경 안 됨
  rec_msg_ = r.msg;
  if (!r.ok) return false;
  ProgramMeta m;
  strncpy(m.name, name, kNameMax);
  m.name[kNameMax] = 0;
  m.duration_ds = r.duration_ds;
  m.delay_ds = 0;
  m.source = 0;
  m.knot_count = 0;
  work_.meta = m;
  const char* why = "";
  work_.valid = validateProgram(work_, set_.target_max_mmh2o, &why);
  rebuild_failed_ = false;
  edit_pending_ = false;                                     // recorder publishes a new canonical program
  loaded_ = true;
  dirty_ = true;
  edit_ctr_++;
  publishProgram_locked();
  eng_.clearDone();
  return true;
#endif
}

// ---------------------------------------------------------------- 리모컨
void App::onRemoteAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len, uint32_t now_ms) {
#if PC_CORE_MINIMAL
  (void)mac6; (void)rssi; (void)payload; (void)len; (void)now_ms; return;
#else
  (void)now_ms;                                                // 큐에서 꺼낼 때의 tick 시각을 쓴다 (단조 보장)
  if (!link_ || !mac6 || !payload) return;
  const uint32_t epoch = inputEpoch();
  Guard g(sl_);
  if (aq_n_ >= kAdvQ) { remote_adv_dropped_++; return; }
  if (len > sizeof(advq_[0].data)) len = sizeof(advq_[0].data);
  AdvIn& a = advq_[(aq_h_ + aq_n_) % kAdvQ];
  a.epoch = epoch;
  a.serial = eng_.progSerial();   // R22J142: the lifecycle state this press was made in
  memcpy(a.mac, mac6, 6);
  a.rssi = rssi;
  a.len = (uint8_t)len;
  memcpy(a.data, payload, len);
  aq_n_++;
#endif
}

bool App::nextRemoteAdv(pcr::AdvOut& a, uint32_t now) {
#if PC_CORE_MINIMAL
  (void)a; (void)now; return false;
#else
  if (!link_) return false;
  Guard l(ll_);
  return link_->nextAdv(a, now);
#endif
}
bool App::remoteAdvActive(uint32_t now) {
#if PC_CORE_MINIMAL
  (void)now; return false;
#else
  if (!link_) return false;
  Guard l(ll_);
  return link_->advActive(now);
#endif
}
bool App::remoteWantScan() {
#if PC_CORE_MINIMAL
  return false;
#else
  if (!link_) return false;
  Guard l(ll_);
  return link_->wantScan();
#endif
}

void App::tickRemote(uint32_t now) {
#if PC_CORE_MINIMAL
  (void)now; return;
#else
  uint32_t epoch = inputEpoch();
  uint32_t serial = 0; bool serial_known = false, serial_mixed = false;   // R22J142: the batch's reception serial
  if (!link_) return;
  if (!ll_->tryLock()) { Guard g(sl_); remote_skipped_++; return; }   // UI 가 NVS 쓰는 중: 이번 tick 은 건너뜀
  pcr::Event evs[16];
  int ne = 0;
  for (int k = 0; k < kAdvQ; k++) {
    AdvIn a;
    bool have = false;
    {
      Guard g(sl_);
      if (aq_n_ > 0) { a = advq_[aq_h_]; aq_h_ = (uint8_t)((aq_h_ + 1) % kAdvQ); aq_n_--; have = true; }
    }
    if (!have) break;
    // Conservative batch: any pre-STOP input makes starts in this batch ineligible.
    if (a.epoch != inputEpoch()) epoch = a.epoch;
    if (!serial_known) { serial = a.serial; serial_known = true; } else if (a.serial != serial) serial_mixed = true;   // a mixed batch qualifies no lifecycle Start / acknowledgement
    link_->onAdv(a.mac, a.rssi, a.data, a.len, now);
  }
  link_->tick(now);
  const bool paired = link_->paired();
  const bool open = link_->pairingOpen();
  const bool sas_pending = link_->sasPending();
  const uint32_t left = link_->pairingRemainingMs(now);
  char sas[8];
  memset(sas, 0, sizeof(sas));
  strncpy(sas, link_->sas(), sizeof(sas) - 1);
  while (ne < 16 && link_->nextEvent(evs[ne])) ne++;
  ll_->unlock();

  Guard g(sl_);
  rstat_.paired = paired;
  rstat_.window_open = open;
  rstat_.window_left_s = open ? (left + 999u) / 1000u : 0u;
  rstat_.sas_ready = sas_pending;
  if (sas_pending) memcpy(rstat_.sas, sas, sizeof(rstat_.sas)); else if (!open) memset(rstat_.sas, 0, sizeof(rstat_.sas));
  for (int i = 0; i < ne; i++) applyRemoteEvent(evs[i], now, epoch, serial, serial_known && !serial_mixed);
  if (!paired || !set_.remote_enabled || open) armed_.store(false);
#endif
}

void App::applyRemoteEvent(const pcr::Event& e, uint32_t now, uint32_t epoch, uint32_t serial, bool serial_known) {
  using pcr::EventType;
  switch (e.type) {
    case EventType::PairingOpened: rstat_.last = PairEvent::Opened; armed_.store(false); break;
    case EventType::SasReady:
      rstat_.last = PairEvent::SasReady; rstat_.sas_ready = true;
      memcpy(rstat_.sas, e.sas, sizeof(rstat_.sas));
      armed_.store(false);
      break;
    case EventType::PairingDone: rstat_.last = PairEvent::Done; rstat_.paired = true; rstat_.sas_ready = false; armed_.store(false); break;
    case EventType::PairingFailed: rstat_.last = (e.reason == pcr::Reason::UserRejected) ? PairEvent::Rejected : PairEvent::Failed; rstat_.sas_ready = false; armed_.store(false); break;
    case EventType::PairingTimeout: rstat_.last = PairEvent::Timeout; rstat_.sas_ready = false; armed_.store(false); break;
    case EventType::Unpaired: rstat_.last = PairEvent::Unpaired; rstat_.paired = false; armed_.store(false); break;
    case EventType::RemotePress: {
      const RunState st = eng_.state();
      // Remote button (current human contract; never a STOP): ONE qualified fresh press of the current Program lifecycle acts once --
      // aligned / re-prepared: its clock starts from t = 0; the natural-end hold (successful completion): the existing GUI completion
      // acknowledgement only (t = 0 re-prepared, no Start; the next fresh press starts it). Qualified = the existing remote-Start predicate
      // (persisted counter, fresh epoch, pairing, remote enabled, remote or open-view permission, a loaded program, nothing waiting) AND the
      // lifecycle serial current when its advert was RECEIVED (a press received in an earlier state never acts later; a mixed batch
      // qualifies none). Every other press while Run / Jog / Cal / a waiting request is IGNORED: never a STOP, acknowledgement, mode change
      // or queued start. The local GUI STOP / button / protections are untouched. The Stopped path keeps its R22J predicate.
      if (e.persisted && lifecyclePress_locked(epoch, serial, serial_known)) {
        if (lifecycleStart_locked(now, epoch)) rstat_.presses_ok++; else { rstat_.rejected++; remote_ignored_++; }
        break;
      }
      // Touch recovery (raw target collection, on-screen STOP hidden) is the same "simply not taken" state as for the lifecycle press:
      // never an accepted, queued Program start behind the modal.
      if (st == RunState::Run || st == RunState::Jog || st == RunState::Cal || pend_.kind || recovery_on_) { rstat_.rejected++; remote_ignored_++; break; }
      bool started = false;
      const bool qualified=e.persisted&&epoch==inputEpoch()&&(!serial_known||serial==eng_.progSerial())&&rstat_.paired&&set_.remote_enabled&&(armed_.load()||(view_open_.load()&&view_permit_.load()))&&loaded_&&st==RunState::Stopped;
      if(qualified){const StartResult result=startProgram_locked(now,epoch);started=result==StartResult::Ok||result==StartResult::Pending;   // R22J: accepted
        if(!started){rstat_.last_start_refusal=result;++rstat_.refusal_seq;}
      }
      if (started) rstat_.presses_ok++;
      else { rstat_.rejected++; remote_ignored_++; }
      break;
    }
    case EventType::ReplayRejected:
    case EventType::AuthRejected: rstat_.rejected++; remote_auth_rej_++; break;
    default: break;
  }
}

bool App::pairOpen() {
#if PC_CORE_MINIMAL
  return false;
#else
  return pairOpenAt(nullptr);
#endif
}
// GUI registration (external remote): PREPARING first.  Same predicates as pairOpenAt; the output is inhibited from the
// request on (pairingHold), but NO consent window is opened and no deadline runs: the native owner checks the cached remote
// images and calls pairReadyAt() when that check is complete.  Cancel / STOP / maintenance / epoch end it (pairCancelAt).
bool App::pairPrepareAt(uint32_t* window_generation) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  (void)window_generation; return false;
#else
  if (!cfg_.external_remote) return false;
  Guard g(sl_); Snapshot s; fillSnapshot_locked(&s,nowMs());
  if(maintenance_on_.load() || ota_hold_.load() || rstat_.window_open || rstat_.preparing || external_pair_commit_ || s.servo_attached || s.pend_kind!=0 ||
     s.state!=RunState::Stopped) return false;
  external_pair_stops_=stopRequests();
  if(eng_.stopPending()) return false;
  armed_.store(false);rstat_.preparing=true;eng_.pairingHold(true);
  if(++rstat_.window_generation==0)++rstat_.window_generation;
  if(window_generation)*window_generation=rstat_.window_generation;
  rstat_.window_left_s=0;
  return true;
#endif
}
uint32_t App::pairPreparation() {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  return 0u;
#else
  Guard g(sl_); return rstat_.preparing ? rstat_.window_generation : 0u;
#endif
}
// The preparation of THIS generation is complete: the real consent window opens now and its 60 s start now.
bool App::pairReadyAt(uint32_t window_generation) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  (void)window_generation; return false;
#else
  if (!cfg_.external_remote) return false;
  Guard g(sl_); Snapshot s; fillSnapshot_locked(&s,nowMs());
  if(!rstat_.preparing || !window_generation || rstat_.window_generation!=window_generation) return false;
  rstat_.preparing=false;
  if((PC_CORE_MINIMAL && external_pair_stops_!=stopRequests()) || maintenance_on_.load() || ota_hold_.load() || s.servo_attached || s.pend_kind!=0 || s.state!=RunState::Stopped){eng_.pairingHold(false);armed_.store(false);return false;}
  rstat_.window_open=true;rstat_.last=PairEvent::Opened;external_pair_until_=nowMs()+60000;rstat_.window_left_s=60;
  return true;
#endif
}
bool App::pairOpenAt(uint32_t* window_generation) {
#if PC_CORE_MINIMAL
  (void)window_generation; return false;
#else
  if (cfg_.external_remote) {
    Guard g(sl_); Snapshot s; fillSnapshot_locked(&s,nowMs());
    // R322: pairing is not a STOP (the old requestStop side effect is gone) and has zero output: Stopped, idle, no pending.
    if(maintenance_on_.load() || ota_hold_.load() || rstat_.window_open || s.servo_attached || s.pend_kind!=0 ||
       s.state!=RunState::Stopped) return false;
    armed_.store(false);rstat_.window_open=true;eng_.pairingHold(true);
    if(++rstat_.window_generation==0)++rstat_.window_generation;
    if(window_generation)*window_generation=rstat_.window_generation;
    rstat_.window_left_s=60;rstat_.last=PairEvent::Opened;external_pair_until_=nowMs()+60000;
    return true;
  }
  if (!link_) return false;
  {
    Guard g(sl_);
    const RunState st = eng_.state();
    if (st == RunState::Run || st == RunState::Jog || st == RunState::Cal) return false;
    armed_.store(false);
  }
  const uint32_t now = nowMs();
  Guard l(ll_);
  return link_->openPairingWindow(now, 60000);
#endif
}
void App::pairConfirm(bool accept) {
#if PC_CORE_MINIMAL
  (void)accept; armed_.store(false); return;
#else
  if (!link_) return;
  const uint32_t now = nowMs();
  armed_.store(false);
  Guard l(ll_);
  link_->confirmPairing(accept, now);
#endif
}
void App::pairCancelAt(uint32_t window_generation) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  (void)window_generation; armed_.store(false); return;
#else
  if(!cfg_.external_remote)return;
  Guard g(sl_);if(window_generation&&rstat_.window_generation!=window_generation)return;
  rstat_.window_open=false;rstat_.preparing=false;eng_.pairingHold(false);armed_.store(false);
#endif
}
void App::pairCancel() {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  armed_.store(false); return;
#else
  if(cfg_.external_remote){pairCancelAt(0);return;}
  if (!link_) return;
  armed_.store(false);
  Guard l(ll_);
  link_->cancelPairing();
#endif
}
bool App::unpair() {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  armed_.store(false); return false;
#else
  if(cfg_.external_remote){   // R322: Stopped-only guidance gate; never a STOP side effect
    {Guard g(sl_);Snapshot s;fillSnapshot_locked(&s,nowMs());
     if(maintenance_on_.load()||ota_hold_.load()||s.servo_attached||s.pend_kind!=0||s.state!=RunState::Stopped)return false;}
    external_unpair_.store(true);pairCancel();externalPaired(false);return true;}
  if (!link_) return false;
  armed_.store(false);
  Guard l(ll_);
  return link_->unpair();
#endif
}

// ---------------------------------------------------------------- R322 "연결" policy gate (writer R)
// The App decides WHEN a connection request may reach the native radio owner; the owner (ConnPort) decides HOW.
// Stopped-only: a local RUN/JOG/CAL, an attached servo, an accepted pending request, console maintenance or the
// recovery screen refuse with NotStopped (guidance; nothing is stopped or cancelled). Cancels always pass through.
// An accepted OTA check holds the engine's maintenance output inhibit until the native owner reports the end
// (otaHoldExit) or reboots; no start is queued behind it and nothing starts automatically afterwards.
// 펌웨어 버전: SlotSelect (otadata write + one restart) takes the same stopped-only admission and OTA output hold as the OTA check;
// the native owner releases it (otaHoldExit) unless it restarts. SlotScan is read-only: it keeps the same stopped-only admission
// but takes no OTA hold; the native owner reads under App::StorageReservation, which is waitable and issues no STOP.
namespace {
bool connTextOk(ConnCmd c, const char* t, size_t n) {
  if (!t) return false;
  if (c == ConnCmd::SetSsid) { if (n < 1 || n > 32) return false; }
  else if (n < 8 || n > 63) return false;                       // WPA2 passphrase
  for (size_t i = 0; i < n; ++i) { const unsigned char ch = (unsigned char)t[i]; if (ch < 0x20 || ch > 0x7e) return false; }
  return true;
}
}  // namespace
ConnResult App::connRequest(ConnCmd cmd, const char* text, size_t len) {
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  (void)cmd; (void)text; (void)len;
  return ConnResult::NoPort;
#else
  ConnPort* port = conn_port_.load();
  if (cmd == ConnCmd::PairCancel) { if (cfg_.external_remote) pairCancel(); return port ? port->request(cmd, nullptr, 0) : ConnResult::NoPort; }
  if (cmd == ConnCmd::OtaCancel) return port ? port->request(cmd, nullptr, 0) : ConnResult::NoPort;
  if (!port) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::NoPort);return ConnResult::NoPort;}
  if ((cmd == ConnCmd::SetSsid || cmd == ConnCmd::SetPsk) && !connTextOk(cmd, text, len)) return ConnResult::BadInput;
  if (cmd == ConnCmd::SlotSelect && !pcslot::labelOk(text, len)) return ConnResult::BadInput;   // the label the user confirmed
  {
    Guard g(sl_);
    const uint32_t stops=stopRequests();
    Snapshot s; fillSnapshot_locked(&s, nowMs());
    if (cfg_.external_remote && rstat_.window_open && (int32_t)(nowMs() - external_pair_until_) >= 0) { rstat_.window_open = false;eng_.pairingHold(false); }
    if (ota_hold_.load()) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppOta);return ConnResult::Busy;}
    // Same short-circuit order and return; record only the first actually evaluated refusal.
    if (maintenance_on_.load()) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppMaintenance);return ConnResult::NotStopped;}
    if (recovery_on_) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppRecovery);return ConnResult::NotStopped;}
    if (s.servo_attached) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppServo);return ConnResult::NotStopped;}
    if (s.pend_kind != 0) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppPending);return ConnResult::NotStopped;}
    if (eng_.stopPending()) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppStopPending);return ConnResult::NotStopped;}
    if (s.state != RunState::Stopped) {if(cmd==ConnCmd::PairStart)pair_accept::app(pair_accept::AppRunState);return ConnResult::NotStopped;}
    if (cmd == ConnCmd::OtaCheck || cmd == ConnCmd::SlotScan || cmd == ConnCmd::SlotSelect) {
      if (rec_.active()) return ConnResult::Busy; // Full recordings are retained, not TLS scratch
      if (rstat_.window_open || rstat_.preparing) return ConnResult::Busy;            // never preempt an open or preparing registration
      if (eng_.storageHeld() || settings_busy_ || io_busy_) return ConnResult::Busy;
      if (cmd != ConnCmd::SlotScan) { ota_hold_.store(true); armed_.store(false); eng_.maintenance(true); ota_admission_stops_.store(stops+1); }   // exactly one internal detach STOP; any other STOP cancels
    }
  }
  switch (cmd) {
    case ConnCmd::SlotScan: return port->request(cmd, nullptr, 0);   // no hold to release: the read runs under a storage reservation
    case ConnCmd::OtaCheck: case ConnCmd::SlotSelect: {
      const ConnResult r = cmd == ConnCmd::SlotSelect ? port->request(cmd, text, len) : port->request(cmd, nullptr, 0);
      if (r != ConnResult::Ok) otaHoldExit();
      return r;
    }
    case ConnCmd::PairStart: {
      if (!cfg_.external_remote) {pair_accept::app(pair_accept::NotExternal);return ConnResult::Refused;}
      uint32_t window_generation=0;
      if (!pairPrepareAt(&window_generation)) {pair_accept::app(pair_accept::OpenRefused);return ConnResult::NotStopped;}   // PREPARING; the window opens at readiness
      pair_accept::app(pair_accept::Queued,window_generation);
      const ConnResult r = port->request(cmd, nullptr, 0);
      if (r != ConnResult::Ok) pairCancelAt(window_generation);
      return r;
    }
    case ConnCmd::Unpair: {
      if (!cfg_.external_remote) return ConnResult::Refused;
      const ConnResult r = port->request(cmd, nullptr, 0);
      if (r == ConnResult::Ok && !unpair()) return ConnResult::NotStopped;
      return r;
    }
    case ConnCmd::SetSsid: case ConnCmd::SetPsk: return port->request(cmd, text, len);   // the port copies; the App keeps nothing
    default: return port->request(cmd, nullptr, 0);
  }
#endif
}
void App::connView(ConnView* out) {
  if (!out) return;
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  *out = ConnView();
  return;
#else
  ConnView v;
  ConnPort* port = conn_port_.load();
  if (port) port->view(&v);
  Guard g(sl_);
  const uint32_t now = nowMs();
  if (cfg_.external_remote && rstat_.window_open && ((PC_CORE_MINIMAL && external_pair_stops_!=stopRequests()) || (int32_t)(now - external_pair_until_) >= 0)) { rstat_.window_open = false;eng_.pairingHold(false); }
  v.remote_paired = rstat_.paired;
  v.pairing = rstat_.window_open;
  v.pair_left_s = v.pairing ? (uint16_t)((external_pair_until_ - now + 999u) / 1000u) : 0;
  v.preparing = rstat_.preparing;
  const uint32_t sig = (v.remote_paired ? 1u : 0u) | (v.pairing ? 2u : 0u) | ((uint32_t)v.pair_left_s << 2) | (v.preparing ? 0x80000000u : 0u);
  if (!conn_init_ || v.seq != conn_port_seq_ || sig != conn_sig_) { conn_init_ = true; conn_port_seq_ = v.seq; conn_sig_ = sig; ++conn_seq_; }
  v.seq = conn_seq_;
  *out = v;
#endif
}
bool App::remoteFwEnter(uint32_t epoch) {
#if PC_CORE_MINIMAL && !(defined(PC_CORE_REMOTE) && PC_CORE_REMOTE)
  (void)epoch; return false;
#else
  Guard g(sl_);
  Snapshot s; fillSnapshot_locked(&s, nowMs());
  if (epoch != inputEpoch() || ota_hold_.load() || maintenance_on_.load() || recovery_on_ || s.servo_attached || s.pend_kind != 0 ||
      eng_.stopPending() || s.state != RunState::Stopped || eng_.storageHeld() || settings_busy_ || io_busy_ || rec_.active()) return false;
  ota_hold_.store(true); armed_.store(false); eng_.maintenance(true);   // output inhibit BEFORE the transfer starts
  return true;
#endif
}
bool App::ioEnter() { Guard g(sl_); if (io_busy_) return false; io_busy_ = true; return true; }
void App::ioExit() { Guard g(sl_); io_busy_ = false; }
void App::otaHoldExit() {
  Guard g(sl_);
  if (!ota_hold_.load()) return;
  if (rec_.storageLent()) return; // an ACTIVE TLS lease still owns this inhibit
  ota_hold_.store(false); armed_.store(false);
  if (!maintenance_on_.load()) eng_.maintenance(false);
}

bool App::otaScratchRelease(uint32_t epoch) {
#if PC_CORE_MINIMAL
  (void)epoch; return false;
#else
  Guard g(sl_);
  return epoch == inputEpoch() && ota_hold_.load() && rec_.lendIdleStorage();
#endif
}
bool App::otaScratchRestore() {
#if PC_CORE_MINIMAL
  return false;
#else
  Guard g(sl_);
  return rec_.restoreStorage();
#endif
}

}  // namespace pc
