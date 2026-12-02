// pc_console.cpp -- see pc_console.h
#include "pc_console.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits>

namespace pc {

namespace {

// ---- 고정 버퍼 JSON 작성기 (힙 없음). 넘치면 ovf. 비유한 실수는 null.
struct JW {
  char* b; size_t cap, n; bool ovf, first;
  JW(char* buf, size_t c) : b(buf), cap(c), n(0), ovf(false), first(true) { if (c) b[0] = 0; }
  void raw(const char* s) {
    const size_t l = strlen(s);
    if (n + l + 1 > cap) { ovf = true; return; }
    memcpy(b + n, s, l); n += l; b[n] = 0;
  }
  void ch(char c) { char t[2] = {c, 0}; raw(t); }
  void jstr(const char* s) {                       // JSON 문자열 이스케이프 (UTF-8 은 그대로)
    ch('"');
    for (; s && *s; s++) {
      const unsigned char c = (unsigned char)*s;
      if (c == '"' || c == '\\') { ch('\\'); ch((char)c); }
      else if (c < 0x20) { char t[8]; snprintf(t, sizeof t, "\\u%04x", c); raw(t); }
      else ch((char)c);
    }
    ch('"');
  }
  void key(const char* k) { if (!first) ch(','); first = false; ch('"'); raw(k); raw("\":"); }
  void open() { ch('{'); first = true; }
  void close() { ch('}'); first = false; }
  void obj(const char* k) { key(k); ch('{'); first = true; }
  void arr(const char* k) { key(k); ch('['); first = true; }
  void endArr() { ch(']'); first = false; }
  void elemObj() { if (!first) ch(','); ch('{'); first = true; }
  void s(const char* k, const char* v) { key(k); jstr(v); }
  void i(const char* k, long v) { key(k); char t[24]; snprintf(t, sizeof t, "%ld", v); raw(t); }
  void u(const char* k, uint32_t v) { key(k); char t[24]; snprintf(t, sizeof t, "%lu", (unsigned long)v); raw(t); }
  void b_(const char* k, bool v) { key(k); raw(v ? "true" : "false"); }
  void f(const char* k, float v, int dec) {
    key(k);
    if (!(v == v) || v - v != 0.0f) { raw("null"); return; }
    char t[40]; snprintf(t, sizeof t, "%.*f", dec, (double)v); raw(t);
  }
  void exact(const char* k,float value){key(k);if(!isfinite(value)){raw("null");return;}char text[32];snprintf(text,sizeof text,"%.9g",(double)value);raw(text);}
  void age(const char* k, uint32_t a) { if (a >= 0xFFFFFFF0u) i(k, -1); else u(k, a); }
};

const char* stateStr(RunState s) {
  switch (s) { case RunState::Stopped: return "stopped"; case RunState::Run: return "run"; case RunState::Jog: return "jog";
    case RunState::Fault: return "fault"; case RunState::Cal: return "cal"; }
  return "?";
}
const char* sourceStr(RunSource s) { return s == RunSource::Manual ? "manual" : (s == RunSource::Program ? "program" : "none"); }
// R22J171 provenance: none (untuned, or saved before provenance was recorded) / identified (Tune Apply) / user_configured (explicit PID edit)
const char* modelSrcStr(uint8_t s) { return s==kMsRetained?"retained":s==kMsInitial?"initial":s==kMsPartial?"partial":s==kMsIdentified?"identified":s==kMsUser?"user_configured":"none"; }
const char* offSrcStr(uint8_t s) { return s == kOsMeasured ? "measured" : (s == kOsConfigured ? "configured" : "none"); }
const char* faultStr(Fault f) {
  switch (f) { case Fault::None: return "none"; case Fault::PressureSensor: return "pressure_sensor"; case Fault::PressureStale: return "pressure_stale";
    case Fault::CurrentInvalid: return "current_invalid"; case Fault::CurrentStale: return "current_stale";
    case Fault::ActuatorLocked: return "actuator_locked"; case Fault::Internal: return "internal"; case Fault::Output: return "output"; }
  return "?";
}
const char* stopStr(StopReason r) {
  switch (r) { case StopReason::User: return "user"; case StopReason::Remote: return "remote"; case StopReason::Fault: return "fault";
    case StopReason::Complete: return "complete"; case StopReason::Back: return "back"; case StopReason::Boot: return "boot";
    case StopReason::Console: return "console"; case StopReason::Calibration: return "calibration"; case StopReason::Button: return "button";
    case StopReason::Goal: return "goal"; case StopReason::Replaced: return "replaced"; case StopReason::Timed: return "timed"; }
  return "?";
}
const char* goalOutcomeStr(GoalOutcome o) {
  switch (o) { case GoalOutcome::None: return "none"; case GoalOutcome::Active: return "active"; case GoalOutcome::Reached: return "reached";
    case GoalOutcome::BudgetExhausted: return "budget_exhausted"; case GoalOutcome::WallTimeout: return "wall_timeout";
    case GoalOutcome::EndpointTrip: return "endpoint_trip"; case GoalOutcome::CurrentLimit: return "current_limit";
    case GoalOutcome::PressureInvalid: return "pressure_invalid_or_stale"; case GoalOutcome::DirectionAway: return "direction_away";
    case GoalOutcome::OutputRefused: return "output_refused"; case GoalOutcome::Stopped: return "stopped"; case GoalOutcome::Fault: return "fault"; }
  return "?";
}
const char* qualStr(CurrentQual q) { return q == CurrentQual::Zeroed ? "zeroed" : (q == CurrentQual::Invalid ? "invalid" : "nominal"); }
const char* phaseStr(ProgPhase p) {
  switch (p) { case ProgPhase::None: return "none"; case ProgPhase::Ready: return "ready"; case ProgPhase::Delay: return "delay";
    case ProgPhase::Running: return "running"; case ProgPhase::Done: return "done"; }
  return "?";
}
const char* startStr(StartResult r) {
  switch (r) { case StartResult::Ok: return "ok"; case StartResult::AlreadyRunning: return "already_running"; case StartResult::NotStopped: return "not_stopped";
    case StartResult::FaultLatched: return "fault_latched"; case StartResult::NoPressure: return "no_pressure"; case StartResult::NoZero: return "no_zero";
    case StartResult::NoCurrent: return "no_current"; case StartResult::OutputDisabled: return "output_disabled"; case StartResult::NoProgram: return "no_program";
    case StartResult::TargetRange: return "target_range"; case StartResult::Busy: return "busy"; case StartResult::BadState: return "bad_state"; case StartResult::Untuned:return "pid_untuned";
    case StartResult::FilteredTravelUnavailable: return "filtered_travel_unavailable";
    case StartResult::NoCutoff: return "no_cutoff"; case StartResult::Pending: return "pending"; }   // R22J: accepted, waiting (pend.why); not a completion
  return "?";
}
const char* fileStr(FileResult r) {
  switch (r) { case FileResult::Ok: return "ok"; case FileResult::NoSd: return "no_sd"; case FileResult::NotFound: return "not_found";
    case FileResult::Exists: return "exists"; case FileResult::BadName: return "bad_name"; case FileResult::Io: return "io";
    case FileResult::Corrupt: return "corrupt"; case FileResult::Full: return "full"; case FileResult::Busy: return "busy"; }
  return "?";
}
const char* calKindStr(CalKind k) { return k == CalKind::PressureZero ? "pressure_zero" : (k == CalKind::CurrentZero ? "current_zero" : "none"); }
const char* calPhaseStr(CalPhase p) {
  switch (p) { case CalPhase::Idle: return "idle"; case CalPhase::Running: return "running"; case CalPhase::Done: return "done"; case CalPhase::Failed: return "failed"; }
  return "?";
}
const char* pairStr(PairEvent e) {
  switch (e) { case PairEvent::None: return "none"; case PairEvent::Opened: return "opened"; case PairEvent::SasReady: return "sas_ready";
    case PairEvent::Done: return "done"; case PairEvent::Failed: return "failed"; case PairEvent::Timeout: return "timeout";
    case PairEvent::Unpaired: return "unpaired"; case PairEvent::Rejected: return "rejected"; }
  return "?";
}

// ---- Settings 필드 표 (콘솔 set/settings 가 공유)
enum KType : uint8_t { KF, KB, KU8, KU16 };
struct SetKey { const char* name; KType t; size_t off; };
#define K(field, type) {#field, type, offsetof(Settings, field)}
const SetKey kKeys[] = {
    K(target_max_mmh2o, KF), K(display_max_mmh2o, KF), K(deadband_mmh2o, KF),
    K(pulse_us, KU16), K(pulse_min_ms, KU16), K(pulse_max_ms, KU16),
    K(neutral_us, KU16), K(jog_max_ms, KU16), K(invert_dir, KB), K(cur_mid_mv, KF), K(cur_mv_per_a, KF),
    K(cur_divider, KF), K(trip_ma, KF), K(cur_zero_acquired, KB), K(cur_zero_mv, KF), K(zero_offset_pa, KF),
    K(zero_valid, KB), K(pipe_addr, KU8), K(atm_addr, KU8), K(remote_enabled, KB), K(detach_after_stop, KB),
    K(brightness, KU8), K(ack_current_nominal, KB),
    // R21A speed-mode user settings (the measured speed tuple is read back separately and is not a `set` key)
    K(spd_period_ms, KU16), K(spd_min_us, KU16), K(spd_max_us, KU16), K(min_drive_pct,KU8), K(i_share_pct,KU8), K(response_ratio,KF),
    // Main121 endpoint escape: PWM offset from neutral (us, not RPM) and time (ms); stored in the PCEX sidecar, not the v7 record
    K(esc_us, KU16), K(esc_ms, KU16)};
#undef K
const int kNKeys = (int)(sizeof(kKeys) / sizeof(kKeys[0]));

bool parseFloat(const char* s, float* out) {
  if (!s || !*s) return false;
  char* end = nullptr;
  const double v = strtod(s, &end);
  if (end == s || *end != 0) return false;
  if (!(v == v) || v - v != 0.0) return false;
  if (v > 3.0e38 || v < -3.0e38) return false;
  *out = (float)v;
  return true;
}
bool parseUInt(const char* s, unsigned long maxv, unsigned long* out) {
  if (!s || !*s || *s == '-') return false;
  char* end = nullptr;
  const unsigned long v = strtoul(s, &end, 0);
  if (end == s || *end != 0 || v > maxv) return false;
  *out = v;
  return true;
}
// Strict decimal: digits only (no sign, prefix, exponent or blanks), at most max_digits long, value <= maxv.
bool parseDec(const char* s, size_t max_digits, unsigned long long maxv, uint32_t* out) {
  if (!s || !*s) return false;
  unsigned long long v = 0;
  size_t n = 0;
  for (; *s; ++s, ++n) {
    if (*s < '0' || *s > '9' || n >= max_digits) return false;
    v = v * 10 + (unsigned long long)(*s - '0');
  }
  if (v > maxv) return false;
  *out = (uint32_t)v;
  return true;
}
bool parseBool(const char* s, bool* out) {
  if (!strcmp(s, "1") || !strcmp(s, "true") || !strcmp(s, "on") || !strcmp(s, "yes")) { *out = true; return true; }
  if (!strcmp(s, "0") || !strcmp(s, "false") || !strcmp(s, "off") || !strcmp(s, "no")) { *out = false; return true; }
  return false;
}

}  // namespace

// RAW-only integer writer: <=10 decimal digits, no printf/float formatting.
namespace {
void rawU32(JW& j,const char* key,uint32_t value){
  char digits[11];unsigned n=0;
  do{digits[n++]=(char)('0'+value%10u);value/=10u;}while(value);
  j.key(key);while(n)j.ch(digits[--n]);
}
void rawF32(JW& j,const char* key,const float& value,bool known){
  static_assert(sizeof(float)==sizeof(uint32_t)&&std::numeric_limits<float>::is_iec559,"RAW requires IEEE754 binary32");
  if(!known){j.key(key);j.raw("null");return;}
  uint32_t bits;memcpy(&bits,&value,sizeof bits);rawU32(j,key,bits);
}
}


Console::Console(App& app, ConsoleHooks* hooks) : app_(app), hooks_(hooks), sink_(nullptr), sink_ctx_(nullptr) {
  n_ = 0; overflow_ = false; discard_ = false;
  armed_ = false; armed_until_ = 0; arm_reqs_ = 0; arm_epoch_ = 0;
  stream_on_ = false; stream_ms_ = kStreamDefaultMs; stream_next_ = 0; stops_ = 0;
  line_[0] = 0; out_[0] = 0;
}

void Console::send(const char* s) {
  if (!sink_) return;
  const size_t l = strlen(s);
  if (l + 2 > sizeof(out_)) return;
  if (s != out_) memcpy(out_, s, l + 1);
  out_[l] = '\n';
  out_[l + 1] = 0;
  sink_(out_, sink_ctx_);
}
void Console::err(const char* msg) {
  JW j(out_, sizeof(out_));
  j.open(); j.b_("ok", false); j.s("err", msg); j.close();
  send(out_);
}
void Console::okSimple() {
  JW j(out_, sizeof(out_));
  j.open(); j.b_("ok", true); j.close();
  send(out_);
}

void Console::doStop() {
  app_.stop(StopReason::Console);                 // 락 없음. 가장 먼저.
  armed_ = false;
  stops_++;
  n_ = 0; overflow_ = false;
  discard_ = true;                                // 이 줄의 나머지는 실행하지 않는다
  send("{\"ok\":true,\"stop\":true}");
}

bool Console::armedNow(uint32_t now) {
  if (!armed_) return false;
  if (app_.stopRequests() != arm_reqs_ || app_.stopEpoch() != arm_epoch_) { armed_ = false; return false; }   // 어떤 stop 이든 취소
  if ((int32_t)(armed_until_ - now) <= 0) { armed_ = false; return false; }
  return true;
}
bool Console::needArm(uint32_t now) {
  if (armedNow(now)) return true;
  err("not armed");
  return false;
}

void Console::onByte(uint8_t c, uint32_t now) {
  if (c == 0x03 || c == '!') { doStop(); return; }
  if (c == '\n' || c == '\r') {
    if (discard_) { discard_ = false; n_ = 0; overflow_ = false; return; }
    if (overflow_) { overflow_ = false; n_ = 0; err("line too long"); return; }
    if (n_ == 0) return;
    line_[n_] = 0;
    n_ = 0;
    execute(now);
    return;
  }
  if (discard_ || overflow_) return;
  if (c < 0x20 && c != '\t') return;
  if (n_ >= kLineMax) { overflow_ = true; return; }
  if (n_ == 0) line_epoch_ = app_.inputEpoch();
  line_[n_++] = (char)c;
}

void Console::tick(uint32_t now) {
  if (armed_) armedNow(now);
  if (stream_on_ && (int32_t)(now - stream_next_) >= 0) {
    stream_next_ = now + stream_ms_;
    emitStream(now);
  }
}

void Console::startResultReply(StartResult r) {
  JW j(out_, sizeof(out_));
  j.open();
  j.b_("ok", r == StartResult::Ok || r == StartResult::Pending);
  if (r == StartResult::Pending) {   // R22J: accepted and kept; it starts when its wait ends (status cmd.pend / cmd.why)
    Snapshot s; app_.getSnapshot(&s);
    static const char* const why[] = {"none", "reservation", "sensor", "identify", "run_ending", "actuator_rest", "endpoint", "program", "current"};
    j.s("result", "pending"); j.s("why", why[s.pend_why <= 8 ? s.pend_why : 0]);
  } else if (r != StartResult::Ok) {
    j.s("err", startStr(r));
    const char* why = app_.lastRefusal();
    if (why && *why) j.s("reason", why);
  } else {
    j.s("result", "ok");
  }
  j.close();
  send(out_);
}

namespace { const char* tdFailStr(uint8_t c); }   // R322: defined below; used by the modelmeta reply
void Console::execute(uint32_t now) {
  char* argv[8];
  int argc = 0;
  char* p = line_;
  while (*p && argc < 8) {
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p) *p++ = 0;
  }
  if (argc == 0) return;
  if (*p) { err("too many arguments"); return; }
  const char* c = argv[0];
  if (!strcmp(c, "r3")) {
#if PC_CORE_MINIMAL
    err("disabled in core variant");
    memset(line_, 0, sizeof(line_)); return;
#else
    if (hooks_ && hooks_->r3CommandAt(argc,argv,out_,sizeof(out_),line_epoch_)) send(out_);
    else err("r3 refused");
    memset(line_,0,sizeof(line_)); return;
#endif
  }

  if (!strcmp(c, "stop")) { doStop(); discard_ = false; return; }
  if (!strcmp(c, "sdlog")) {   // v0.1.50: local SD diagnostic log toggle; grants no arm, motion or network
    if (hooks_ && hooks_->sdlog(argc, argv, line_epoch_, now, out_, sizeof(out_))) send(out_); else err("sdlog unavailable");
    return;
  }
  if (!strcmp(c,"qual")) {
    if(argc!=2){err("usage: qual timing|events|sensors|heap|tasks0|tasks1");return;}
    if(hooks_&&hooks_->qualification(argv[1],out_,sizeof out_))send(out_);else err("qualification unavailable or section invalid");
    return;
  }

  if (!strcmp(c, "help")) {
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true);
#if PC_CORE_MINIMAL
    j.s("cmds", "help ver status tunediag tunetrace ctrace modelmeta settings set zero cal target start goal pwm ackfault stream arm stop i2c sys qual touch touchhold sdlog");
#else
    j.s("cmds", "help ver status tunediag tunetrace settings set settings-reset zero cal target start jog goal pwm prog rec pair unpair remote ackfault stream arm stop i2c sys"
#if !PC_CORE_MINIMAL && defined(PC_FILTERED_ENDPOINT400_TRIAL) && PC_FILTERED_ENDPOINT400_TRIAL
          " endpoint400"
#endif
    );
#endif
    j.s("stop", "Ctrl-C or ! anywhere");
    j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "ver")) {
    InfoStatus in;
    app_.getInfo(&in);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.s("fw", in.fw_version); j.s("board", in.board); j.s("panel", in.panel);
    j.u("proto", 1); j.b_("output_enabled", in.output_enabled); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "touchhold")) {
    if (argc != 4) { err("usage: touchhold x y duration_ms (1..2000, armed)"); return; }
    if (!needArm(now)) return;
    unsigned values[3] = {0,0,0};
    const unsigned limits[3] = {319,239,2000};
    for (int i=0;i<3;++i) {
      const char* digit=argv[i+1];
      if (!*digit) { err("touchhold range"); return; }
      for (;*digit;++digit) {
        if (*digit<'0' || *digit>'9' || values[i]>(limits[i]/10)) { err("touchhold range"); return; }
        values[i]=values[i]*10+unsigned(*digit-'0');
        if (values[i]>limits[i]) { err("touchhold range"); return; }
      }
    }
    if (!values[2]) { err("touchhold range"); return; }
    if ((int32_t)(armed_until_-now) < (int32_t)values[2]) { err("touchhold arm window too short"); return; }
    if (line_epoch_ != app_.inputEpoch() || !hooks_ || !hooks_->touchHoldAt(values[0],values[1],values[2],line_epoch_)) { err("touchhold unavailable or stopped"); return; }
    JW j(out_,sizeof(out_));j.open();j.b_("ok",true);j.s("touchhold","queued");j.u("duration_ms",values[2]);j.close();send(out_);return;
  }
  if (!strcmp(c, "touch")) {
    if (argc != 3) { err("usage: touch x y (armed)"); return; }
    if (!needArm(now)) return;
    char* ex = nullptr; char* ey = nullptr;
    long x = strtol(argv[1], &ex, 10), y = strtol(argv[2], &ey, 10);
    if (!*argv[1] || !*argv[2] || *ex || *ey || x < 0 || x >= 320 || y < 0 || y >= 240) { err("touch range"); return; }
    if (line_epoch_ != app_.inputEpoch() || !hooks_ || !hooks_->touchAt((int)x, (int)y, line_epoch_)) { err("touch unavailable or stopped"); return; }
    okSimple(); return;
  }
  if (!strcmp(c, "status")) { cmdStatus(now); return; }
  if (!strcmp(c, "tunediag")) { cmdTuneDiag(argc, argv); return; }
  if (!strcmp(c, "modelmeta")) {   // R322: the optional model-metadata sidecar (the 63-key settings / PCSG v7 core replies are unchanged)
    static const char* const stn[] = {"unknown", "valid", "absent", "torn", "tuple_mismatch", "version_unknown"};
    JW j(out_, sizeof(out_)); j.open(); j.b_("ok", true); j.u("rec_v", app_.modelMetaVersion());
    {
      ModelMeta322 m; MetaStatus322 st = MetaStatus322::Unknown; app_.modelMeta(1, &m, &st);
      j.obj("speed"); j.s("status", stn[(uint8_t)st <= 5 ? (uint8_t)st : 0]); j.u("end", m.end); j.s("end_name", m.end ? tdFailStr(m.end) : "unknown");
      j.u("meas", m.meas); j.u("quality", m.quality); j.u("reasons", m.reasons); j.u("manual", m.manual); j.close();
    }
    j.close(); if (j.ovf) err("reply too long"); else send(out_); return;
  }
  if (!strcmp(c, "tunetrace")) { cmdTuneTrace(argc, argv); return; }
  if (!strcmp(c, "ctrace")) { cmdCurrentTrace(argc, argv); return; }   // Main115 MG90 follow-up: read-only
  if (!strcmp(c, "settings")) {
    if (argc == 1) { cmdSettings(); return; }
    if (argc == 2 && !strcmp(argv[1], "reset")) {
      const SetResult r = app_.resetSettingsEx();
      if (r == SetResult::Ok) okSimple();
      else err(r == SetResult::Busy ? "busy (running)" : "io");
      return;
    }
    err("usage: settings | settings reset");
    return;
  }
  if (!strcmp(c, "set")) { cmdSet(argc, argv); return; }

  if (!strcmp(c, "zero")) {
    if (argc != 2) { err("usage: zero pressure|current"); return; }
    CalKind k;
    if (!strcmp(argv[1], "pressure")) k = CalKind::PressureZero;
    else if (!strcmp(argv[1], "current")) k = CalKind::CurrentZero;
    else { err("usage: zero pressure|current"); return; }
    startResultReply(app_.startCalAt(k, line_epoch_));
    return;
  }
  if (!strcmp(c, "cal")) {
    if (argc != 2 || strcmp(argv[1], "status")) { err("usage: cal status"); return; }
    CalStatus cs;
    app_.getCal(&cs);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.s("kind", calKindStr(cs.kind)); j.s("phase", calPhaseStr(cs.phase));
    j.u("progress", cs.progress); j.u("total", cs.total); j.f("result", cs.result, 3); j.f("spread", cs.spread, 3);
    j.s("msg", cs.msg ? cs.msg : ""); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "target")) {
    float v;
    if (argc != 2 || !parseFloat(argv[1], &v)) { err("usage: target <mmH2O>"); return; }
    Snapshot s;
    app_.getSnapshot(&s);
    if (s.state == RunState::Run && !needArm(now)) return;      // 실행 중 목표 변경은 구동에 해당
    const SetResult r = app_.setTarget(v);
    if (r == SetResult::Ok) {
      app_.getSnapshot(&s);
      JW j(out_, sizeof(out_));
      j.open(); j.b_("ok", true); j.f("target", s.target_mmh2o, 1); j.close(); send(out_);
    } else err(r == SetResult::Busy ? "busy (program running)" : "range");
    return;
  }
  if (!strcmp(c, "start")) {
    float v;
    if (argc != 3 || strcmp(argv[1], "manual") || !parseFloat(argv[2], &v)) { err("usage: start manual <mmH2O>"); return; }
    if (!needArm(now)) return;
    startResultReply(app_.startManualAt(v, line_epoch_));
    return;
  }
#if !PC_CORE_MINIMAL && defined(PC_FILTERED_ENDPOINT400_TRIAL) && PC_FILTERED_ENDPOINT400_TRIAL
  if (!strcmp(c, "endpoint400")) {
    if (argc != 3 || strcmp(argv[1], "once") || (strcmp(argv[2], "open") && strcmp(argv[2], "close"))) {
      err("usage: endpoint400 once open|close"); return;
    }
    if (!needArm(now)) return;
    startResultReply(app_.valveEndpoint400OnceAt(!strcmp(argv[2], "open") ? Dir::Open : Dir::Close, line_epoch_));
    return;
  }
#endif
  if (!strcmp(c, "jog")) {
#if PC_CORE_MINIMAL
    // Timed legacy jog has no independent native output lease.
    err("disabled in core variant");
#else
    unsigned long ms;
    Dir d;
    if (argc != 3 || !parseUInt(argv[2], 65535, &ms)) { err("usage: jog open|close <ms>"); return; }
    if (!strcmp(argv[1], "open")) d = Dir::Open;
    else if (!strcmp(argv[1], "close")) d = Dir::Close;
    else { err("usage: jog open|close <ms>"); return; }
    if (!needArm(now)) return;
    startResultReply(app_.jogAt(d, (uint16_t)ms, line_epoch_));
#endif
    return;
  }
  if (!strcmp(c, "pwm")) {
    // R22E read-only output evidence: REGISTER readback (setup/timer frequency, resolution, duty, GPIO21 out-select/enable, input
    // enable, interrupt type) and on-chip PAD-INPUT edges since the last attach; never a shaft, valve or connector-waveform claim.
    if (argc != 1) { err("usage: pwm"); return; }
    OutputObs o; const bool have = app_.outputEvidence(&o); JogStatus js; app_.jogStatus(&js);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.b_("obs", have); j.s("evidence", "register_readback+gpio21_pad_input_edges");
    if (have) {
      j.obj("reg"); j.b_("cfg_ok", o.cfg_ok); j.u("cfg_fault", o.cfg_fault); j.u("setup_hz", o.setup_hz); j.u("timer_hz", o.timer_hz);
      j.u("res_bits", o.res_bits); j.u("duty", o.duty); j.u("cmd_us", o.cmd_us); j.u("out_sel", o.out_sel); j.b_("out_en", o.out_en);
      j.b_("in_en", o.in_en); j.u("int_type", o.int_type); j.close();
      j.obj("pad"); j.b_("armed", o.armed); j.u("armed_ms", o.armed_us / 1000u); j.u("rises", o.rises); j.u("falls", o.falls);
      j.u("last_rise_age_ms", o.last_rise_age_us == 0xFFFFFFFFu ? 0xFFFFFFFFu : o.last_rise_age_us / 1000u);
      j.u("w_last_us", o.w_last_us); j.u("w_min_us", o.w_min_us); j.u("w_max_us", o.w_max_us); j.u("period_us", o.period_us); j.close();
    }
    j.obj("jog"); j.u("id", js.id); j.i("dir", js.dir); j.u("req_ms", js.req_ms); j.u("granted_ms", js.granted_ms); j.u("delivered_ms", js.delivered_ms);
    static const char* const kOut[] = {"none", "active", "done", "stopped", "fault", "refused"};
    j.s("outcome", kOut[(int)js.outcome < 6 ? (int)js.outcome : 0]); j.u("t_start", js.t_start); j.u("t_end", js.t_end);
    j.b_("p_start_valid", js.p_start_valid); j.f("p_start", js.p_start, 2); j.b_("p_end_valid", js.p_end_valid); j.f("p_end", js.p_end, 2);
    j.f("peak_ma", js.peak_ma, 1); j.b_("out_obs", js.out_obs); j.b_("out_cfg_ok", js.out_cfg_ok); j.u("out_rises", js.out_rises); j.u("out_w_us", js.out_w_us);
    j.close();
    j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "goal")) {
    if (argc == 1) {                                  // read-only record of the current/last goal run
      GoalStatus g;
      app_.getGoal(&g);
      JW j(out_, sizeof(out_));
      j.open(); j.b_("ok", true); j.u("id", g.id); j.b_("active", g.active); j.s("dir", g.dir > 0 ? "open" : (g.dir < 0 ? "close" : "none"));
      j.f("target", g.target, 1); j.s("outcome", goalOutcomeStr(g.outcome)); j.f("start", g.start, 2); j.f("last", g.last, 2); j.f("best", g.best, 2);
      j.u("budget_ms", g.budget_ms); j.u("drive_ms", g.drive_ms); j.u("quanta", g.quanta); j.u("samples", g.samples); j.u("t0", g.t0); j.u("t_end", g.t_end);
      j.s("stop", g.outcome == GoalOutcome::Stopped ? stopStr(g.stop) : "none"); j.s("fault", faultStr(g.fault));
      j.close();
      if (j.ovf) err("reply too long"); else send(out_);
      return;
    }
#if PC_CORE_MINIMAL
    // Keep the bare diagnostic above; no armed motion variant in core.
    err("disabled in core variant");
#else
    static const char* const kUse = "usage: goal [open|close <mmH2O> <drive_ms>]";
    float t;
    uint32_t ms;
    Dir d;
    if (argc != 4) { err(kUse); return; }
    if (!strcmp(argv[1], "open")) d = Dir::Open;
    else if (!strcmp(argv[1], "close")) d = Dir::Close;
    else { err(kUse); return; }
    if (!parseFloat(argv[2], &t) || !parseDec(argv[3], 5, Engine::kGoalDriveCapMs, &ms)) { err(kUse); return; }
    if (!needArm(now)) return;
    startResultReply(app_.goalAt(d, t, ms, line_epoch_));
#endif
    return;
  }
#if PC_CORE_MINIMAL
  if (!strcmp(c, "prog") || !strcmp(c, "rec") || !strcmp(c, "pair") || !strcmp(c, "unpair") || !strcmp(c, "remote") || !strcmp(c, "endpoint400")) {
    err("disabled in core variant");
    return;
  }
#else
  if (!strcmp(c, "prog")) { cmdProg(argc, argv, now); return; }
  if (!strcmp(c, "rec")) {
    if (argc != 2) { err("usage: rec start|stop"); return; }
    if (!strcmp(argv[1], "start")) { startResultReply(app_.startRecord()); return; }
    if (!strcmp(argv[1], "stop")) {
      const bool ok = app_.stopRecord();
      JW j(out_, sizeof(out_));
      j.open(); j.b_("ok", ok); if (!ok) j.s("err", "record failed"); j.s("msg", app_.lastRecordMsg()); j.close(); send(out_);
      return;
    }
    err("usage: rec start|stop");
    return;
  }
  if (!strcmp(c, "pair")) { cmdPair(argc, argv); return; }
  if (!strcmp(c, "unpair")) {
    const bool ok = app_.unpair();
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.b_("persisted", ok); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "remote")) {
    if (argc != 3 || strcmp(argv[1], "arm") || (strcmp(argv[2], "on") && strcmp(argv[2], "off"))) { err("usage: remote arm on|off"); return; }
    const bool on = !strcmp(argv[2], "on");
    if (on && !needArm(now)) return;                           // 리모컨 시작 허용은 시작 능력을 여는 일 -> 콘솔 arm 필요
    app_.setRemoteArmed(on);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.b_("remote_armed", app_.remoteArmed()); j.close(); send(out_);
    return;
  }
#endif
  if (!strcmp(c, "ackfault")) {
    const bool a = app_.ackFault();
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.b_("acked", a); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "stream")) {
    if (argc < 2 || argc > 3) { err("usage: stream on|off [ms]"); return; }
    if (!strcmp(argv[1], "off")) { stream_on_ = false; okSimple(); return; }
    if (strcmp(argv[1], "on")) { err("usage: stream on|off [ms]"); return; }
    unsigned long ms = kStreamDefaultMs;
    if (argc == 3 && !parseUInt(argv[2], 600000UL, &ms)) { err("bad ms"); return; }
    if (ms < kStreamMinMs) ms = kStreamMinMs;
    stream_on_ = true;
    stream_ms_ = (uint32_t)ms;
    stream_next_ = now + stream_ms_;
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.u("stream_ms", stream_ms_); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "arm")) {
    if (line_epoch_ != app_.inputEpoch()) { err("arm input invalidated by STOP"); return; }
    if (argc == 2 && !strcmp(argv[1], "off")) {
      armed_ = false;
      if (hooks_) hooks_->touchDisarm(); // revoke any outstanding synthetic owner before ACK
      okSimple(); return;
    }
    unsigned long sec;
    if (argc != 2 || !parseUInt(argv[1], 120, &sec) || sec < 5) { err("usage: arm <5..120>|off"); return; }
    armed_ = true;
    armed_until_ = now + (uint32_t)sec * 1000u;
    arm_reqs_ = app_.stopRequests();
    arm_epoch_ = app_.stopEpoch();
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.u("armed_s", (uint32_t)sec); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "i2c")) {
    if (argc != 2 || strcmp(argv[1], "scan")) { err("usage: i2c scan"); return; }
    uint8_t found[32];
    int nf = 0;
    if (!hooks_ || !hooks_->i2cScan(found, 32, &nf)) { err("unsupported"); return; }
    if (nf < 0) nf = 0;
    if (nf > 32) nf = 32;
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.arr("found");
    for (int i = 0; i < nf; i++) { if (i) j.ch(','); char t[8]; snprintf(t, sizeof t, "%u", (unsigned)found[i]); j.raw(t); }
    j.endArr(); j.close(); send(out_);
    return;
  }
  if (!strcmp(c, "sys")) {
    frag_[0] = 0;
    if (!hooks_ || !hooks_->sys(frag_, sizeof(frag_))) { err("unsupported"); return; }
    frag_[sizeof(frag_) - 1] = 0;
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true);
    if (frag_[0]) { j.ch(','); j.raw(frag_); }
    j.close(); send(out_);
    return;
  }
  err("unknown command");
}

// ---- R7 tunediag: locked copy first, serialization after the lock is released. Fixed buffers, no allocation, no actuation.
namespace {
const char* tdFailStr(uint8_t c) {
  switch (c) { case kTdRunning: return "running"; case kTdOk: return "ok"; case kTdPressure: return "pressure_invalid_or_stale"; case kTdFault: return "fault";
    case kTdTimeoutTotal: return "total_timeout"; case kTdTarget: return "target_or_limit_reached"; case kTdBaseline: return "baseline_unstable";
    case kTdPulseTime: return "pulse_time_mismatch"; case kTdDirection: return "direction_mismatch"; case kTdCloseRefused: return "close_refused";
    case kTdBidir: return "bidirectional_mismatch"; case kTdPidRange: return "pid_out_of_range"; case kTdTrip: return "endpoint_trip";
    case kTdNoResponse: return "no_response_or_model_misfit"; case kTdBadState: return "bad_state"; case kTdStop: return "stop";
    case kTdSeekExhausted: return "seek_budget_exhausted"; case kTdHeadroom: return "pressure_headroom"; case kTdUnsettled: return "unsettled_after_burst"; case kTdFastResponse: return "fast_response_unresolved";
    case kTdSpeedModel: return "speed_model_invalid"; case kTdRateBudget: return "rate_budget_exhausted"; case kTdEnvelope: return "operating_envelope";
    case kTdPlateau: return "open_response_plateau"; case kTdNoReverse: return "no_response_after_loss";
    case kTdLimited: return "limited_model";
    case kTdPressureLimit: return "pressure_limit"; case kTdNoNewInfo: return "no_new_safe_input";
    case kTdAlign: return "target_alignment_failed"; }   // Main128 (appended)   // R322 (appended)   // R22J: a LIMITED candidate (incomplete identification); R22J171: saved only by an explicit Apply
  return "?";
}
const char* tdReqStr(uint8_t c) {
  switch (c) { case kTdReqNone: return "none"; case kTdReqOk: return "accepted"; case kTdReqApp: return "app_busy"; case kTdReqState: return "state_gate";
    case kTdReqOutput: return "output_disabled"; case kTdReqServoHold: return "servo_hold_button"; case kTdReqTarget: return "target_range";
    case kTdReqSensor: return "sensor_gate"; case kTdReqHeadroom: return "headroom_limit_blocked"; case kTdReqEpoch: return "epoch_stop"; case kTdReqPulse: return "pulse_min_over_cap"; case kTdReqTrace: return "trace_storage"; }
  return "?";
}
const char* tdPhaseName(int p) {
  switch (p) { case 0: return "ready"; case 1: return "baseline"; case 2: return "open_pulse"; case 3: return "open_observe"; case 4: return "close_pulse";
    case 5: return "close_observe"; case 6: return "review"; case 7: return "failed"; case 8: return "cancelled";
    case 9: return "seek_settle"; case 10: return "seek_burst"; case 11: return "rebaseline";
    case 12: return "open_pulse_lo"; case 13: return "open_observe_lo"; case 14: return "close_pulse_lo"; case 15: return "close_observe_lo";
    case 16: return "rate_settle"; case 17: return "rate_pulse"; case 18: return "align"; }
  return "?";
}
const char* tdAttOutStr(uint8_t o) {
  switch (o) { case 0: return "none"; case 1: return "fit_ok"; case 2: return "amp_to_seek"; case 3: return "failed"; }
  return "?";
}
const char* tdEvStr(uint8_t k) {
  switch (k) { case kEvMove: return "move"; case kEvNeutral: return "neutral"; case kEvDetach: return "detach"; case kEvStopNeutral: return "stop_neutral";
    case kEvMoveRefused: return "refused"; }
  return "?";
}
const char* tdFitStr(uint8_t k) {
  switch (k) { case kFitOk: return "ok"; case kFitCount: return "n_lt_80"; case kFitSpan: return "span_lt_8s"; case kFitPulse: return "pulse_le_0";
    case kFitWindow: return "end_windows"; case kFitAmp: return "amplitude"; case kFitStable: return "tail_stability"; case kFitCross: return "crossings";
    case kFitRange: return "tau_dead_range"; case kFitRms: return "rms"; case kFitPid: return "pid_range"; case kFitFast: return "fast_unresolved"; case kFitPending: return "pending"; case kFitConsistency: return "model_consistency"; }
  return "?";
}
const char* rateClsStr(uint8_t c) {
  switch (c) { case kRcPending: return "pending"; case kRcMove: return "move"; case kRcStall: return "stall"; case kRcReverse: return "reverse";
    case kRcCurved: return "not_steady"; case kRcShort: return "short_window"; case kRcRoom: return "room_leg"; case kRcDisturbed: return "disturbed";
    case kRcUnsupported: return "unsupported_horizon"; }
  return "?";
}
const char* rateFailStr(uint8_t c) {
  switch (c) { case kRfOk: return "ok"; case kRfNoMoveAtMax: return "no_move_at_max"; case kRfReverse: return "reverse"; case kRfCurved: return "not_steady";
    case kRfDirection: return "direction"; case kRfTooFew: return "too_few_moving"; case kRfSlope: return "slope_not_positive"; case kRfRange: return "synthesis_range";
    case kRfRoom: return "room"; case kRfBudget: return "budget"; case kRfShort: return "short_window"; case kRfDisturbed: return "disturbed";
    case kRfInconsistent: return "bracket_inconsistent"; case kRfMisfit: return "speed_curve_not_linear";
    case kRfNoise: return "rate_resolution_out_of_reach"; }
  return "?";
}
// R22C (F5): which statistic a refusal detail a +- b is (pc_rate.h TuneDetailStat)
const char* detailStatStr(uint8_t s) {
  switch (s) { case kDsRate: return "rate_mm_s"; case kDsResp: return "settled_response_mm"; case kDsDrift: return "drift_change_mm_s";
    case kDsCurv: return "curvature_mm_s2"; case kDsRatio: return "residual_ratio_vs_quantile"; case kDsZ: return "pooled_curvature_z_vs_quantile";
    case kDsLof: return "line_chi2_per_dof_vs_quantile"; case kDsPrec: return "design_rate_se_vs_needed_mm_s";
    case kDsPlateau: return "plateau_level_vs_target_mm"; }
  return "?";
}
void rowU(JW& j, unsigned long v) { char t[24]; snprintf(t, sizeof t, ",%lu", v); j.raw(t); }
void rowF(JW& j, float v, int dec) {
  if (!(v == v) || v - v != 0.0f) { j.raw(",null"); return; }
  char t[72]; snprintf(t, sizeof t, ",%.*f", dec, (double)v); j.raw(t);
}
void tdHeader(JW& j, const TuneDiag& d, const char* sec) {
  j.open(); j.b_("ok", true); j.s("td", sec); j.u("v", 2); j.u("run", d.run_id); j.u("rev", d.rev); j.u("now", d.now_ms);
}
void tdSetObj(JW& j, const char* key, const TdSet& s) {
  j.obj(key);
  j.u("pulse_us", s.pulse_us); j.u("neutral_us", s.neutral_us); j.u("pmin_ms", s.pulse_min_ms); j.u("pmax_ms", s.pulse_max_ms);
  j.b_("invert", s.invert); j.b_("cz_acq", s.cur_zero_acq); j.b_("zero_valid", s.zero_valid); j.b_("pid_valid", s.pid_valid);
  j.f("trip_ma", s.trip_ma, 1); j.f("limit", s.limit, 1); j.f("tmax", s.target_max, 1); j.f("zero_pa", s.zero_offset_pa, 3); j.f("cz_mv", s.cur_zero_mv, 3);
  j.close();
}
void tdPulseObj(JW& j, const char* key, const TdPulse& p) {
  j.obj(key);
  j.i("dir", p.dir); j.u("att", p.attempts); j.u("ref", p.refused); j.u("req_ms", p.req_ms); j.u("req_t", p.req_t);
  j.b_("started", p.started); j.u("start_t", p.start_t); j.i("start_us", p.start_us);
  j.b_("ended", p.ended); j.u("end_t", p.end_t); j.i("end_us", p.end_us);
  j.b_("detached", p.detached); j.u("detach_t", p.detach_t); j.u("deliv_ms", p.delivered_ms);
  j.close();
}
}  // namespace

// R22 rate-stage rows, one owner-block page (6 rows). Raw measured operands plus the derived values a reader can recompute:
// r = sign (s_in - s_pre) mm/s, a = sign (post - pre) mm, j = a - r T mm, se_j = sqrt(2 se_lvl^2 + T^2 se_r^2), T = deliv_ms/1000,
// sign +1 open / -1 close. flags: 1 room leg (not analyzed), 2 ended at the target, 4 endpoint trip, 8 interrupted. Edges: software
// move/neutral command ticks (not a measured shaft motion).
// R22B 'tunediag vg': the run's pooled empirical variogram of quiet accepted segments (gamma per lag in samples, mm^2, with the
// observed-resolution floor and running maximum applied), its sill, long-run inflation, dof and decision quantile.
// R22C: + the long-horizon support: committed half-extent lsup, model support sup (lags), model points beyond K (nl, paged
// as 'vgl0..vgl2': [mean lag, gamma] of the least concave majorant) and the acquisition segment lengths.
bool vgJson(const TuneDiag& d, const VgPage& v, char* out, size_t cap, int page) {
  JW j(out, cap);
  static const char* const names[] = {"vg", "vgl0", "vgl1", "vgl2"};
  tdHeader(j, d, names[page >= 0 && page < 3 ? page + 1 : 0]);
  j.u("vg_run", v.run); j.b_("valid", v.vg); j.u("K", v.K); j.u("segs", v.segs); j.u("n", v.n); j.u("d", v.d);
  j.f("step", v.step, 4); j.f("q", v.q, 4); j.f("sill", v.sill, 6); j.f("infl_lr", v.infl_lr, 3); j.f("df", v.df, 2); j.f("t", v.tcrit, 3);
  j.u("lsup", v.lsup); j.u("sup", v.sup); j.u("nl", v.nl); { char b[32]; snprintf(b, sizeof b, "%.4e", (double)v.q2); j.key("q2"); j.raw(b); }
  // R22C: the quiet acquisitions of the rate stage (count; the latest: result running / supported / budget / not_quiet,
  // R22F: + sample_gaps / unsupported, gap restarts, lost samples, largest interval ms, longest segment, most samples of one
  // tick, longest support evaluation us;
  // segment restarts, required horizon and segment length in samples, planned-contrast dof, start/end tick, model support)
  { static const char* const ar[] = {"running", "supported", "budget", "not_quiet", "sample_gaps", "unsupported"}; const TdSpeed& s = d.spd;
    j.obj("acq"); j.u("n", s.acq_n); j.s("res", ar[s.acq_res <= 5 ? s.acq_res : 0]); j.u("rst", s.acq_rst); j.u("h", s.acq_h); j.u("len", s.acq_len); j.f("nu", s.acq_nu, 2);
    j.u("t0", s.acq_t0); j.u("t1", s.acq_t1); j.u("sup", s.sup);
    j.u("gap", s.acq_gap); j.u("drop", s.acq_drop); j.u("gmax", s.acq_gmax); j.u("lmax", s.acq_lmax); j.u("qmax", s.acq_qmax); j.u("wus", s.acq_wus); j.close(); }
  j.arr("seg");
  for (int i = 0; i < v.nseg && i < kVgLongSegs; ++i) { if (!j.first) j.ch(','); j.first = false; char b[12]; snprintf(b, sizeof b, "%u", (unsigned)v.seg[i]); j.raw(b); }
  j.endArr();
  if (page < 0) {
    j.arr("g");
    for (int k = 1; k <= v.K && k <= kVgMaxLag; ++k) { if (!j.first) j.ch(','); j.first = false; char b[20]; snprintf(b, sizeof b, "%.6f", (double)v.g[k]); j.raw(b); }
    j.endArr();
  } else {
    j.u("first", v.first);
    j.arr("gl");
    for (int i = 0; i < v.cnt && i < kVgLongPage; ++i) { if (!j.first) j.ch(','); j.first = false; char b[40]; snprintf(b, sizeof b, "[%.2f,%.6f]", (double)v.hl[i], (double)v.gl[i]); j.raw(b); }
    j.endArr();
  }
  j.close();
  return !j.ovf;
}
bool ratePageJson(const TuneDiag& d, const RatePage& p, int page, char* out, size_t cap) {
  JW j(out, cap);
  static const char* const names[] = {"rate0", "rate1", "rate2", "rate3"};
  tdHeader(j, d, names[page >= 0 && page < 4 ? page : 0]);
  j.s("err", p.err == kTrOk ? "ok" : (p.err == kTrRange ? "range" : "unavailable")); j.u("rate_run", p.run);
  // R22B appends: pre-drive slope SE, drift-adjusted settled response ad and SE, drift change dd and SE, the row's decision
  // quantile and local residual ratio. j = ad - r T and se_j = sqrt(se_a^2 + T^2 se_r^2) (drift-adjusted, exact contrasts).
  // R22C appends: the largest contrast lag (samples) and the variogram support at the close, and the Welch-Satterthwaite dof
  // of the rate, settled-response and drift-change contrasts; se_r, se_a, se_d, curv_se (and se_j) are decision-scale SEs;
  // on_ms: the latest motion onset the in-drive data allow (ms after the delayed edge; the rate window starts tau later).
  j.s("cols", "i,t,dir,u,req_ms,deliv_ms,cls,flags,n_in,pre,post,se_lvl,s_in,s_pre,r,se_r,curv,curv_se,a,j,se_j,start_t,end_t,start_us,detached,se_pre,ad,se_a,dd,se_d,tq,kap,kin,kinq,hor,sup,nu_r,nu_a,nu_d,on_ms");
  j.u("page", (unsigned)page); j.u("n", p.n); j.u("first", p.first);
  j.arr("rows");
  for (int i = 0; i < p.cnt; ++i) {
    const TdRateRow& r = p.rows[i];
    if (!j.first) j.ch(',');
    j.first = false;
    char t[96]; snprintf(t, sizeof t, "[%u,%lu,\"%s\",%u,%u,%u,", (unsigned)(p.first + i), (unsigned long)r.t, r.dir == 0 ? "open" : "close", (unsigned)r.u, (unsigned)r.req_ms, (unsigned)r.deliv_ms); j.raw(t);
    j.jstr(rateClsStr(r.cls)); rowU(j, r.flags); rowU(j, r.n_in);
    const float sg = r.dir == 0 ? 1.0f : -1.0f, T = r.deliv_ms * 0.001f, rr = sg * (r.s_in - r.s_pre), a = sg * (r.post - r.pre);
    rowF(j, r.pre, 3); rowF(j, r.post, 3); rowF(j, r.se_lvl, 4); rowF(j, r.s_in, 3); rowF(j, r.s_pre, 3); rowF(j, rr, 3); rowF(j, r.se_r, 3);
    rowF(j, r.curv, 3); rowF(j, r.curv_se, 3); rowF(j, a, 3); rowF(j, r.ad - rr * T, 3); rowF(j, sqrtf(r.se_a * r.se_a + T * T * r.se_r * r.se_r), 3);
    rowU(j, r.start_t); rowU(j, r.end_t); { char u[24]; snprintf(u, sizeof u, ",%d,%s", (int)r.start_us, r.detached ? "true" : "false"); j.raw(u); }
    rowF(j, r.se_pre, 3); rowF(j, r.ad, 3); rowF(j, r.se_a, 4); rowF(j, r.dd, 3); rowF(j, r.se_d, 3); rowF(j, r.tq, 3); rowF(j, r.kap, 3); rowF(j, r.kin, 3); rowF(j, r.kinq, 3);
    rowU(j, r.hor); rowU(j, r.sup); rowF(j, r.nu_r, 1); rowF(j, r.nu_a, 1); rowF(j, r.nu_d, 1); rowU(j, r.on_ms); j.raw("]");
  }
  j.endArr();
  j.close();
  return !j.ovf;
}

const char* tdAlStateStr(uint8_t s) {
  switch (s) { case kAsNone: return "none"; case kAsSettle: return "settle"; case kAsDrive: return "drive"; case kAsGap: return "gap";
    case kAsDone: return "aligned"; case kAsFailed: return "failed"; }
  return "?";
}
const char* tdAlWhyStr(uint8_t w) {
  switch (w) { case kAwNone: return "none"; case kAwBlocked: return "direction_latched"; case kAwNoResponse: return "no_response";
    case kAwAway: return "pressure_moved_away"; case kAwBudget: return "drive_budget"; case kAwLegs: return "not_converged";
    case kAwWall: return "wall_time"; case kAwSamples: return "pressure_samples";
    case kAwUnstable: return "pressure_unstable"; }
  return "?";
}
bool tuneDiagJson(const TuneDiag& d, const char* sec, char* out, size_t cap) {
  JW j(out, cap);
  tdHeader(j, d, sec);
  if (!strcmp(sec, "rep")) {   // R18: repeated attempts at the search duration, per-direction averaged-trace provenance
    const TdRepeat& r = d.rep;
    static const char* const prov[] = {"unobserved", "measured", "observed_unidentified"};
    static const char* const res[] = {"none", "limited_pid", "low_confidence_pid"};
    j.u("ms", r.duration_ms); j.s("search_dir", r.search_dir > 0 ? "open" : (r.search_dir < 0 ? "close" : "none")); j.u("n", r.n);
    j.s("result", r.result < 3 ? res[r.result] : "?");
    static const char* const why[] = {"none", "no_model", "contrary_wrong_sign", "repeat_spread", "search_ceiling"};
    j.s("why", r.why < 5 ? why[r.why] : "?");
    j.arr("dir");
    for (int k = 0; k < 2; ++k) {
      j.elemObj(); j.s("d", k == 0 ? "open" : "close"); j.u("att", r.attempted[k]); j.u("use", r.usable[k]); j.u("wrong", r.wrong[k]);
      j.u("inv", r.invalid[k]); j.s("prov", r.prov[k] < 3 ? prov[r.prov[k]] : "?"); j.b_("assumed", r.assumed[k]); j.u("fit", r.fit_stage[k]);
      j.u("bins", r.bins[k]); j.u("drv", r.driven_ms[k]); j.f("noise", r.noise[k], 3); j.f("end", r.end[k], 3); j.f("ev", r.evidence[k], 3);
      j.b_("fitted", r.prov[k] == 1); j.b_("spread_bad", r.var_bad[k]); j.f("spread", r.spread[k], 3); j.f("spread_gate", r.spread_gate[k], 3); j.close();
    }
    j.endArr();
    j.close();
    return !j.ovf;
  }
  if (!strcmp(sec, "low")) {   // R21: low-confidence PID derivation (bounds/assumptions, never a stored model)
    const TdLowConf& l = d.low;
    static const char* const res[] = {"none", "derived", "refused"};
    static const char* const src[] = {"none", "repeat_measured", "repeat_below_gate_bound", "search_no_response_bound", "wrong_sign_magnitude_bound"};
    static const char* const tim[] = {"none", "fitted_model", "assumed_settled_1s", "assumed_window_2s"};
    j.s("result", l.result < 3 ? res[l.result] : "?"); j.b_("low_confidence", d.low_confidence);
    j.s("timing", l.timing_src < 4 ? tim[l.timing_src] : "?");
    j.f("k", l.k, 6); j.f("tau", l.tau, 3); j.f("dead", l.dead, 3); j.f("A", l.A, 3); j.f("A_cap", l.A_cap, 3); j.b_("kp_capped", l.capped);
    j.f("ratio", l.ratio, 3); j.f("kp_ceiling", l.cap, 4); j.f("ti_s", l.ti, 1); j.f("td_s", l.td, 3);
    j.arr("dir");
    for (int k = 0; k < 2; ++k) {
      j.elemObj(); j.s("d", k == 0 ? "open" : "close"); j.s("gain", l.gain_src[k] < 5 ? src[l.gain_src[k]] : "?");
      j.f("k", l.k_dir[k], 6); j.f("resp", l.resp[k], 3); j.f("gate", l.gate[k], 3); j.u("span_ms", l.span_ms[k]); j.close();
    }
    j.endArr();
    j.close();
    return !j.ovf;
  }
  if (!strcmp(sec, "repa")) {   // R18: one row per repeated attempt (search rectangle excluded)
    const TdRepeat& r = d.rep;
    static const char* const out[] = {"pending", "usable", "wrong_sign", "invalid"};
    j.u("n", r.n);
    j.arr("att");
    for (int i = 0; i < kTdRepAttempts && i < r.n; ++i) {
      const TdRepAttempt& a = r.att[i];
      j.elemObj(); j.i("dir", a.dir); j.s("out", a.outcome < 4 ? out[a.outcome] : "?"); j.u("ms", a.nominal_ms); j.u("drv", a.driven_ms);
      j.i("edge_off", a.edge_off_ms); j.u("pre", a.pre_n); j.u("post", a.post_n); j.u("late", a.late_n); j.u("t_ref", a.t_ref); j.u("t_edge", a.t_edge);
      j.f("ref", a.ref, 3); j.f("noise", a.noise, 3); j.f("resp", a.resp, 3); j.close();
    }
    j.endArr();
    j.close();
    return !j.ovf;
  }
  if (!strcmp(sec, "al")) {   // Main128: the target alignment before identification
    const TdAlign& a = d.al;
    j.s("state", tdAlStateStr(a.state)); j.s("why", tdAlWhyStr(a.why)); j.f("target", a.target, 1); j.f("tol", a.tol, 1);
    j.f("start", a.start, 2); j.f("level", a.level, 2); j.i("dir", a.dir); j.u("legs", a.legs); j.u("settles", a.settles);
    j.u("quanta", a.quanta); j.i("first_us", a.first_us); j.u("drive_ms", a.drive_ms); j.b_("unsettled", a.unsettled);
    j.u("t0", a.t0); j.u("t_done", a.t_done);
    j.close();
    return !j.ovf;
  }
  if (!strcmp(sec, "sum")) {
    j.s("state", d.run_id == 0 ? "none" : (d.finalized ? "final" : "active"));
    j.obj("req"); j.u("seq", d.req_seq); j.u("t", d.req_t); j.f("target", d.req_target, 1); j.f("gauge", d.req_gauge, 2);
    j.s("stage", tdReqStr(d.req_stage)); j.s("res", startStr((StartResult)d.req_result)); j.s("why", d.req_why); j.close();
    j.obj("res"); j.u("t0", d.t_start); j.u("t_fin", d.t_fin); j.f("target", d.target, 1); j.u("probe_ms", d.probe_req_ms);
    j.s("fail", tdFailStr(d.fail)); j.s("msg", d.fin_msg); j.s("fin_phase", tdPhaseName(d.fin_phase)); j.s("live_phase", tdPhaseName(d.live_phase));
    j.s("fin_stop", d.fail == kTdStop ? stopStr((StopReason)d.fin_stop) : "none"); j.s("fin_fault", faultStr((Fault)d.fin_fault));
    // R22J: warnings carried with the result (kTq* bits), quality-negative rate rows, LIMITED result, the requested target and the
    // quality/convenience ending a best-effort result replaced (its original code and message); none of them is a refusal
    j.u("quality", d.quality); j.u("q_neg", d.q_neg); j.b_("limited", d.limited); j.f("requested", d.requested, 1);
    j.s("warn", d.warn_code ? tdFailStr(d.warn_code) : "none"); j.s("warn_msg", d.warn_msg ? d.warn_msg : ""); j.u("q_synth", d.q_synth); j.close();
    if(d.minimum_ms){j.obj("minimum");j.u("ms",d.minimum_ms);j.s("measured_dir",d.minimum_dir>0?"open":"close");
      j.b_("symmetric_assumed",d.minimum_symmetric);j.b_("low_confidence",d.low_confidence);j.close();}
    j.obj("base"); j.u("n", d.base_n); j.f("min", d.base_min, 2); j.f("max", d.base_max, 2); j.f("mean", d.base_mean, 2); j.f("noise", d.base_noise, 2);
    j.b_("ok", d.base_ok); j.u("eval_t", d.base_eval_t); j.close();
    j.obj("adm"); j.u("rw_ticks", d.rw_ticks); j.u("rw_t0", d.rw_t0); j.u("rw_t1", d.rw_t1); j.u("refused", d.adm_refused); j.u("mask", d.adm_mask); j.u("t", d.adm_t); j.close();
    j.obj("cur"); j.u("n", d.cur_n); j.u("drive_n", d.cur_drive_n); j.u("invalid_n", d.cur_invalid_n); j.f("max_ma", d.ma_max, 1); j.u("max_t", d.ma_max_t);
    j.b_("max_drive", d.ma_max_drive); j.u("trip_kind", d.trip_kind); j.f("trip_ma", d.trip_ma, 1); j.u("trip_t", d.trip_t); j.i("trip_dir", d.trip_dir);
    j.s("trip_phase", d.trip_kind ? tdPhaseName(d.trip_phase) : "none"); j.b_("trip_active", d.trip_pulse_active);
    j.u("d_trips_open", d.d_trips_open); j.u("d_trips_close", d.d_trips_close); j.u("d_idle_hi", d.d_idle_hi); j.close();
    j.b_("set_same", d.set_same); j.u("apply", d.apply); j.b_("cancel_after_review", d.cancelled_after_review);
    j.u("p_fresh", d.p_fresh);
  } else if (!strcmp(sec, "ph") || !strcmp(sec, "ph2")) {
    static const char* const nm[kTdPhases] = {"baseline", "open_pulse", "open_observe", "close_pulse", "close_observe", "seek_settle", "seek_burst", "rebaseline"};
    const bool second = !strcmp(sec, "ph2");   // ph: indices 0..4 (R7 layout), ph2: 5..7 (R8 exploration phases)
    j.arr("ph");
    for (int i = second ? 5 : 0; i < (second ? kTdPhases : 5); ++i) {
      const TdPhase& p = d.ph[i];
      j.elemObj(); j.s("n", nm[i]); j.b_("in", p.entered); j.u("vis", p.visits); j.u("t0", p.t0); j.u("t1", p.t1); j.u("cnt", p.n);
      j.f("first", p.first, 2); j.f("last", p.last, 2); j.f("min", p.mn, 2); j.f("max", p.mx, 2);
      j.f("ma_drv", p.ma_drive, 1); j.f("ma_idle", p.ma_idle, 1); j.u("drv_n", p.cur_drive_n); j.u("idle_n", p.cur_idle_n); j.close();
    }
    j.endArr();
  } else if (!strcmp(sec, "sk")) {
    // R8 exploration summary. Software command time only: sk_drive_ms is NOT shaft travel and a burst of delivered 0 would not be a physical zero.
    j.obj("seek"); j.u("enter", d.sk_enter); j.u("n", d.sk_n); j.u("rows", d.sk_n < (unsigned)kTdSeekRows ? d.sk_n : (unsigned)kTdSeekRows);
    j.u("drive_ms", d.sk_drive_ms); j.u("burst_cap_ms", Engine::kSeekBurstCapMs);
    j.u("settle_min_ms", Engine::kSeekSettleMinMs); j.u("settle_cap_ms", Engine::kSeekSettleCapMs);
    j.u("t0", d.sk_t0); j.u("t1", d.sk_t1); j.u("unsettled", d.sk_unsettled); j.u("refused", d.sk_refused);
    j.f("ref0", d.sk_ref0, 2); j.f("last", d.sk_last, 2); j.f("resp_max", d.sk_resp_max, 2); j.f("qual", d.sk_qual, 2); j.f("qual_gate", d.sk_qual_gate, 2); j.u("qual_ms", d.sk_qual_ms);
    // R13: command edge -> acquisition stamp of the first sample beyond the onset threshold (first / latest), and the longest unanswered
    // exposure in the working region. Software command time and plant/transport together: not a motor start, rotation or RPM.
    j.u("lat0_ms", d.sk_lat0); j.u("lat_ms", d.sk_lat); j.u("slo_ms", d.sk_slo_ms);
    // R22E: working-region losses (re-entry close legs started) and the highest settled level at a loss
    j.u("loss_n", d.sk_loss_n); j.f("loss_lvl", d.sk_loss_lvl, 2);
    j.close();
    j.obj("rebase"); j.u("n", d.rb_n); j.f("min", d.rb_min, 2); j.f("max", d.rb_max, 2); j.f("mean", d.rb_mean, 2); j.f("noise", d.rb_noise, 2);
    j.f("room", d.rb_room, 2); j.b_("ok", d.rb_ok); j.u("t", d.rb_t); j.close();
    j.u("attempts", d.attempt_n);
    j.s("att_cols", "req_ms,deliv_ms,outcome,stage,n,t_pulse,t_end,base,noise,end,amp,amp_gate");
    j.arr("att");
    for (int i = 0; i < kTdAttempts && i < d.attempt_n; ++i) {
      const TdAttempt& a = d.att[i];
      if (!j.first) j.ch(',');
      j.first = false;
      char t[96]; snprintf(t, sizeof t, "[%u,%u,\"%s\",", (unsigned)a.req_ms, (unsigned)a.deliv_ms, tdAttOutStr(a.outcome)); j.raw(t);
      j.jstr(tdFitStr(a.stage));
      rowU(j, a.n); rowU(j, a.t_pulse); rowU(j, a.t_end);
      rowF(j, a.base, 2); rowF(j, a.noise, 2); rowF(j, a.end, 2); rowF(j, a.amp, 2); rowF(j, a.amp_gate, 2);
      j.raw("]");
    }
    j.endArr();
  } else if (sec[0] == 's' && sec[1] == 'k' && sec[2] >= '0' && sec[2] <= '3' && !sec[3]) {
    // 16 rows per page; row = [t_start,req_ms,deliv_ms,before,after,settle_ms,flags] (flags 1 settled, 2 qualified, 4 reverse, 8 timing/refusal fault,
    // 16 close leg, 32 ended by its pressure level, 64 room leg, 128 first answer after unanswered drives; see pc_tune_diag.h)
    const unsigned page = (unsigned)(sec[2] - '0'), n = d.sk_n < (unsigned)kTdSeekRows ? d.sk_n : (unsigned)kTdSeekRows;
    j.s("cols", "t,req_ms,deliv_ms,before,after,settle_ms,flags"); j.u("page", page); j.u("n", n); j.u("first", page * 16);
    j.arr("sk");
    for (unsigned i = page * 16; i < n && i < page * 16 + 16; ++i) {
      const TdSeek& r = d.sk[i];
      if (!j.first) j.ch(',');
      j.first = false;
      char t[48]; snprintf(t, sizeof t, "[%lu,%u,%u", (unsigned long)r.t_start, (unsigned)r.req_ms, (unsigned)r.deliv_ms); j.raw(t);
      rowF(j, r.before, 2); rowF(j, r.after, 2); rowU(j, r.settle_ms); rowU(j, r.flags);
      j.raw("]");
    }
    j.endArr();
    // R22E: row kinds in the same order (0 ordinary, 1 re-entry close leg after a working-region loss, 2 first open after it)
    j.arr("kind");
    for (unsigned i = page * 16; i < n && i < page * 16 + 16; ++i) {
      if (!j.first) j.ch(',');
      j.first = false;
      char t[8]; snprintf(t, sizeof t, "%u", (unsigned)d.sk[i].kind); j.raw(t);
    }
    j.endArr();
  } else if (!strcmp(sec, "pulse")) {
    j.s("src", "sw_cmd"); j.u("n_move", d.n_move); j.u("n_safe", d.n_safe); j.u("n_stop_neutral", d.n_stop_neutral);
    j.u("stop_seen_t", d.stop_seen_t); j.u("ev_n", d.ev_n); j.u("ev_dropped", d.ev_dropped);
    tdPulseObj(j, "open", d.pulse[0]); tdPulseObj(j, "close", d.pulse[1]);
  } else if (!strcmp(sec, "ev")) {
    j.s("src", "sw_cmd"); j.s("cols", "t,kind,us,dir"); j.u("n", d.ev_n); j.u("dropped", d.ev_dropped);
    j.arr("ev");
    for (int i = 0; i < d.ev_n; ++i) {
      if (!j.first) j.ch(',');
      j.first = false;
      char t[64]; snprintf(t, sizeof t, "[%lu,\"%s\",%d,%d]", (unsigned long)d.ev[i].t_ms, tdEvStr(d.ev[i].kind), (int)d.ev[i].us, (int)d.ev[i].dir);
      j.raw(t);
    }
    j.endArr();
  } else if (!strcmp(sec, "set")) {
    j.b_("same", d.set_same); tdSetObj(j, "s0", d.set0); tdSetObj(j, "s1", d.set1);
  } else if (!strcmp(sec, "spd")) {
    // R22/R22B speed-mode Tune: bound context, the measured noise model (R22B: the run's variogram summary; the table is
    // 'tunediag vg') and the levels derived from it, the two high-amplitude lag fits, the per-direction measured speed curve
    // (amplitude bracket, sustained-rate slope k with SE and its upper confidence bound, start offset u0 with SE and its lower
    // bound, Birge ratio, budget-boundary flag), the candidate and the typed refusal detail. PWM offsets are commands (us
    // from neutral), not RPM. r/k: pressure rate mm/s and mm/(s*us); noise sd/sdv/unit/levels mm; se1: SE of a settled 1 s
    // mean (detect/aim derive from it); cand kp us/mm, ki us/(mm*s), kd us*s/mm, gain = SIMC design slope
    // max over directions of max(k, k_up / GM_tight) mm/(s*us).
    static const char* const res[] = {"none", "candidate", "refused", "limited"};   // R22J: 3 = LIMITED candidate
    const TdSpeed& v = d.spd;
    j.s("schema", "r22c_rate_v3");
    j.u("u_hi", v.u_hi);
    j.u("period_ms", v.period_ms); j.u("max_us", v.max_us); j.u("min_us", v.min_us); j.u("gen", v.gen);
    j.s("result", res[v.result <= 3 ? v.result : 0]); j.u("rows", v.n_rows);
    j.obj("noise"); j.u("n", v.nm.n); j.b_("valid", v.nm.valid); j.f("sd", v.nm.sd, 4); j.f("rho", v.nm.rho, 3); j.f("infl", v.nm.infl, 3);
    j.f("hz", v.nm.hz, 2); j.f("df", v.nm.df, 2); j.f("t", v.nm.tcrit, 3); j.f("unit", v.nm.unit(), 3); j.f("slope", v.nm.slope, 4); j.f("slope_se", v.nm.slope_se, 4);
    j.f("mean", v.nm.mean, 2); j.f("p2p", v.nm.p2p, 2); j.u("refs", v.nm_refs); j.f("quant", kGaugeQuantMm, 4);
    j.b_("vg", v.nm.vg); j.f("sdv", v.nm.sdv, 4); j.f("infl_lr", v.nm.infl_lr, 3); j.f("q", v.nm.q, 4); j.u("K", v.nm.K); j.u("segs", v.nm.segs); j.close();
    j.obj("levels"); j.f("amp_gate", v.amp_gate, 3); j.f("aim", v.aim, 3); j.f("onset", v.onset, 3); j.f("detect", v.detect, 3); j.f("se1", v.se1, 4);
    j.f("kq", kStatKq, 1); j.f("z_alpha", kStatZAlpha, 4); j.f("z_beta", kStatZBeta, 4); j.close();
    j.s("model_cols", "gain,tau,dead");
    j.arr("models");
    for (int k = 0; k < 2; ++k) {
      const TdModel& m = v.m[k];
      if (!j.first) j.ch(',');
      j.first = false;
      j.raw(k == 0 ? "[\"hi_open\"" : "[\"hi_close\"");
      rowF(j, m.gain, 6); rowF(j, m.tau, 3); rowF(j, m.dead, 3); j.raw("]");
    }
    j.endArr();
    j.obj("ident"); j.s("stage", rateFailStr(v.id.stage)); j.f("theta_s", v.id.theta, 3); j.f("tc_s", v.id.tc, 3); j.f("gain", v.id.gain, 6); j.close();
    j.s("dir_cols", "u_stall,u_move,u_next,n,done,fail,r_hi,se_hi,k,se_k,k_up,u0,se_u0,u0_low,start,birge,budget,cz,lof,lofq");
    j.arr("dir");
    for (int k = 0; k < 2; ++k) {
      const TdRateDir& r = v.id.d[k];
      if (!j.first) j.ch(',');
      j.first = false;
      char t[64]; snprintf(t, sizeof t, "[%u,%u,%u,%u,%s,", (unsigned)r.u_stall, (unsigned)r.u_move, (unsigned)r.u_next, (unsigned)r.n, r.done ? "true" : "false"); j.raw(t);
      j.jstr(rateFailStr(r.fail));
      rowF(j, r.r_hi, 3); rowF(j, r.se_hi, 3); rowF(j, r.k, 6); rowF(j, r.se_k, 6); rowF(j, r.k_up, 6); rowF(j, r.u0, 2); rowF(j, r.se_u0, 2); rowF(j, r.u0_low, 2); rowF(j, r.start, 2);
      rowF(j, r.birge, 3); j.raw(r.budget ? ",true" : ",false"); rowF(j, r.cz, 3); rowF(j, r.lof, 3); rowF(j, r.lofq, 3); j.raw("]");
    }
    j.endArr();
    j.obj("cand"); j.b_("valid", v.cand.valid);
    j.f("kp", v.cand.valid ? v.cand.kp : NAN, 6); j.f("ki", v.cand.valid ? v.cand.ki : NAN, 6); j.f("kd", v.cand.valid ? v.cand.kd : NAN, 6);
    j.f("gain", v.cand.valid ? v.cand.gain : NAN, 6); j.f("tau", v.cand.valid ? v.cand.tau_s : NAN, 3); j.f("dead", v.cand.valid ? v.cand.dead_s : NAN, 3);
    j.u("open_us", v.cand.open_us); j.u("close_us", v.cand.close_us);
    j.s("open_src", offSrcStr(offSrc(v.off_src, 0))); j.s("close_src", offSrcStr(offSrc(v.off_src, 1))); j.close();   // R22J171
    j.obj("cfg"); j.u("open_us", v.cfg_off[0]); j.u("close_us", v.cfg_off[1]); j.s("open_src", offSrcStr(offSrc(v.cfg_src, 0))); j.s("close_src", offSrcStr(offSrc(v.cfg_src, 1))); j.close();
    j.obj("fail"); j.s("why", rateFailStr(v.fail.why)); j.s("dir", v.fail.dir ? "close" : "open"); j.u("u", v.fail.u); j.u("u2", v.fail.u2);
    j.f("a", v.fail.a, 3); j.f("b", v.fail.b, 3); j.s("stat", detailStatStr(v.fail.stat)); j.close();
  } else if (!strcmp(sec,"rp")) {
    // R22H rate-plan wait page: the latest planned rate rectangle whose pre-work readings were older than their freshness windows
    // at the output clock and that waited detached for newer readings (pc_tune_diag.h TdRatePend)
    static const char* const res[]={"waiting","launched","horizon","headroom","budget","refused","target","cancelled","run_ended"};
    const TdRatePend& r=d.spd.rp;
    j.s("policy","pending_fresh_launch_v1");j.u("n",r.n);j.u("rep",r.rep);j.u("n_exp",r.n_exp);j.s("res",r.n?(r.res<9?res[r.res]:"?"):"none");
    j.u("mask",r.mask);j.u("t_plan",r.t_plan);j.u("t_out",r.t_out);j.u("work_ms",r.work_ms);j.u("p_age",r.p_age);j.u("c_age",r.c_age);
    j.u("t_launch",r.t_launch);j.u("gap_ms",r.gap_ms);j.u("hl",r.hl);j.u("h",r.h);j.u("sup",r.sup);
  } else if (!strncmp(sec,"fitr",4)) {
    // R22G decision/capture page (speed mode evidence; the fit/fitq contracts stay unchanged): the refusing conjuncts and their
    // operands at the completed evaluation, whether that refusal is the acquisition's decision, and the admission cadence.
    j.s("policy","single_decision_v1");
    const int o=sec[4]=='1'?1:0;
    j.s("cols","slot,t,lvl,stage,why,fin,fine_ms,fine,miss,gmax,rms,q_train,q_held,q_tail,rms_gate");
    j.arr("fitr");
    for(int k=0;k<kTdProbes;++k){
      if(!(d.fit_have[o]&(1u<<k)))continue;
      const LagFitDiag& f=d.fit[o][k];if(!j.first)j.ch(',');j.first=false;
      char t[24];snprintf(t,sizeof t,"[%d,%lu,%u,",k,(unsigned long)d.fit_t[o][k],(unsigned)f.lvl);j.raw(t);j.jstr(tdFitStr(f.stage));
      rowU(j,f.why);rowU(j,f.fin);rowU(j,f.fine_ms);rowU(j,f.fine);rowU(j,f.miss);rowU(j,f.gmax);
      rowF(j,f.rms,4);rowF(j,f.q_train,4);rowF(j,f.q_held,4);rowF(j,f.q_tail,4);rowF(j,f.rms_gate,4);j.raw("]");
    }
    j.endArr();
  } else if (!strncmp(sec,"fitq",4)) {
    // R15 separate quality page: legacy fit columns and their TX budget stay intact.
    j.s("policy","resolved_lag_v2");j.f("null_tau_s",.05f,3);j.f("lambda_floor_s",2,1);
    const int o=sec[4]=='1'?1:0;
    j.s("cols","slot,t,lvl,stage,nt,nh,train_rms,held_rms,null_rms,null_held_rms,resolution");
    j.arr("fitq");
    for(int k=0;k<kTdProbes;++k){
      if(!(d.fit_have[o]&(1u<<k)))continue;
      const LagFitDiag& f=d.fit[o][k];if(!j.first)j.ch(',');j.first=false;
      char t[24];snprintf(t,sizeof t,"[%d,%lu,%u,",k,(unsigned long)d.fit_t[o][k],(unsigned)f.lvl);j.raw(t);j.jstr(tdFitStr(f.stage));
      rowU(j,f.nt);rowU(j,f.nh);rowF(j,f.train_rms,4);rowF(j,f.held_rms,4);rowF(j,f.null_rms,4);rowF(j,f.null_held_rms,4);rowF(j,f.resolution,4);j.raw("]");
    }
    j.endArr();
  } else {   // fit0 / fit1
    j.s("model", "applied_ramp_v1");j.s("origin", "applied_start");
    const int o = sec[3] == '1' ? 1 : 0;
    j.s("cols", "slot,t,lvl,stage,n,off,acc,rej_pre,rej_win,rej_gap,rej_full,rej_nan,tlast,pulse,base,noise,ne,nb,end,earl,amp,amp_gate,stab,stab_gate,t28,t63,tau,dead,t_need,rms,rms_gate,gain");
    j.u("have", d.fit_have[o]);
    j.arr("fit");
    for (int k = 0; k < kTdProbes; ++k) {
      if (!(d.fit_have[o] & (1u << k))) continue;
      const LagFitDiag& f = d.fit[o][k];
      if (!j.first) j.ch(',');
      j.first = false;
      char t[24]; snprintf(t, sizeof t, "[%d,%lu,%u,", k, (unsigned long)d.fit_t[o][k], (unsigned)f.lvl); j.raw(t);
      j.jstr(tdFitStr(f.stage));
      rowU(j, f.n); rowU(j, f.offered); rowU(j, f.accepted); rowU(j, f.rej_pre); rowU(j, f.rej_window); rowU(j, f.rej_gap); rowU(j, f.rej_full); rowU(j, f.rej_nan);
      rowF(j, f.t_last, 2); rowF(j, f.pulse, 1); rowF(j, f.base, 2); rowF(j, f.noise, 2); rowU(j, f.ne); rowU(j, f.nb);
      rowF(j, f.end, 2); rowF(j, f.earlier, 2); rowF(j, f.amp, 2); rowF(j, f.amp_gate, 2); rowF(j, f.stab, 2); rowF(j, f.stab_gate, 2);
      rowF(j, f.t28, 2); rowF(j, f.t63, 2); rowF(j, f.tau, 2); rowF(j, f.dead, 2); rowF(j, f.t_need, 2); rowF(j, f.rms, 2); rowF(j, f.rms_gate, 2); rowF(j, f.gain, 4);
      j.raw("]");
    }
    j.endArr();
  }
  j.close();
  return !j.ovf;
}

// R22B: kept out of line so its locked VgPage copy lives on the console stack only while this reply is built.
__attribute__((noinline)) void Console::sendVg(int page) {
  VgPage v; app_.getVgPage(&v, page);
  if (vgJson(td_, v, out_, sizeof(out_), page)) send(out_); else err("reply too long");
}
void Console::cmdTuneDiag(int argc, char** argv) {
  // `all` keeps the R7 seven-section set; the R8 sections (ph2, sk, sk0..sk3) are read by name, one at a time (each reply is one
  // section; the 4096-byte TX ring drops whole replies that do not fit, so a long burst of sections is not a complete read).
  static const char* const secs[] = {"sum", "ph", "pulse", "ev", "set", "fit0", "fit1", "ph2", "sk", "sk0", "sk1", "sk2", "sk3", "fitq0", "fitq1", "spd", "rate0", "rate1", "rate2", "rate3", "vg", "vgl0", "vgl1", "vgl2", "fitr0", "fitr1", "rp", "al", "rep", "repa", "low"};
  static const size_t kAll = 7;
  const char* want = argc >= 2 ? argv[1] : "sum";
  if (argc > 2) { err("usage: tunediag [sum|ph|pulse|ev|set|fit0|fit1|ph2|sk|sk0|sk1|sk2|sk3|fitq0|fitq1|spd|rate0..rate3|vg|vgl0..vgl2|fitr0|fitr1|rp|al|rep|repa|low|all]"); return; }
  const bool all = !strcmp(want, "all");
  bool known = all;
  for (size_t i = 0; i < sizeof(secs) / sizeof(secs[0]); ++i) if (!strcmp(want, secs[i])) known = true;
  if (!known) { err("usage: tunediag [sum|ph|pulse|ev|set|fit0|fit1|ph2|sk|sk0|sk1|sk2|sk3|fitq0|fitq1|spd|rate0..rate3|vg|vgl0..vgl2|fitr0|fitr1|rp|al|rep|repa|low|all]"); return; }
  app_.getTuneDiag(&td_);                           // one locked copy; everything below runs without the lock
  for (size_t i = 0; i < sizeof(secs) / sizeof(secs[0]); ++i) {
    if (all ? i >= kAll : strcmp(want, secs[i])) continue;
    if (!strncmp(secs[i], "rate", 4)) {   // R22: rows come from the owner-provided block, one bounded locked page copy
      const int page = secs[i][4] - '0';
      app_.getRatePage(page, &rp_);
      if (ratePageJson(td_, rp_, page, out_, sizeof(out_))) send(out_); else err("reply too long");
      continue;
    }
    if (!strcmp(secs[i], "vg")) { sendVg(-1); continue; }   // R22B: the run's variogram, its own bounded locked copy
    if (!strncmp(secs[i], "vgl", 3)) { sendVg(secs[i][3] - '0'); continue; }   // R22C: one page of long-horizon model points
    if (tuneDiagJson(td_, secs[i], out_, sizeof(out_))) send(out_); else err("reply too long");
  }
}

namespace {
const char* trStStr(uint8_t s) { return s == kTrCollecting ? "collecting" : (s == kTrClosed ? "closed" : "none"); }
const char* trWhyStr(uint8_t w) {
  switch (w) { case kTrWhyNextPulse: return "next_pulse"; case kTrWhyRunEnd: return "run_end"; case kTrWhyStop: return "stop"; case kTrWhyFault: return "fault"; case kTrWhySeekEnd: return "seek_end"; }
  return "none";
}
// Complete = closed by the next pulse or by the run's own end, nothing truncated, no missing or invalid sample inside the window.
bool trComplete(const TrSummary& s) {
  return s.st == kTrClosed && (s.why == kTrWhyNextPulse || s.why == kTrWhyRunEnd || s.why == kTrWhySeekEnd) && s.over == 0 && s.miss == 0 && s.inval == 0;
}
void trDirFields(JW& j, const TrSummary& s) {
  j.s("st", trStStr(s.st)); j.s("why", trWhyStr(s.why)); j.s("org", s.org == kTrOrgSeek ? "seek" : "ident"); j.u("att", s.att); j.u("repl", s.repl);
  j.u("n", s.n); j.u("pre_n", s.pre_n); j.u("over", s.over); j.u("dup", s.dup); j.u("stale", s.stale); j.u("inval", s.inval); j.u("miss", s.miss);
  if (s.st == kTrNone) j.i("cs", -1); else j.u("cs", s.cs);
  if (s.have_ce) j.u("ce", s.ce); else j.i("ce", -1);
  if (s.have_cd) j.u("cd", s.cd); else j.i("cd", -1);
  j.u("rev", s.rev); j.b_("cmp", trComplete(s));
}
void trConst(JW& j) { j.u("cap", kTrCap); j.u("pre", kTrPre); j.u("pg", kTrPage); j.s("clk", "tick_ms"); }
}  // namespace

bool tuneTraceInfoJson(const TuneTraceInfo& ti, char* out, size_t cap) {
  JW j(out, cap);
  j.open(); j.b_("ok", true); j.s("tt", "info"); j.u("v", 2); j.u("run", ti.run); j.b_("act", ti.active); trConst(j);
  j.obj("open"); trDirFields(j, ti.d[0]); j.close();
  j.obj("close"); trDirFields(j, ti.d[1]); j.close();
  j.close();
  return !j.ovf;
}

bool tuneTracePageJson(const TuneTracePage& tp, char* out, size_t cap) {
  JW j(out, cap);
  if (tp.err != kTrOk) {
    static const char* const names[] = {"ok", "unavailable", "active", "range", "stale_run"};
    j.open(); j.b_("ok", false); j.s("err", names[tp.err <= (uint8_t)kTrStaleRun ? tp.err : (uint8_t)kTrUnavailable]); j.u("run", tp.run);
    if (tp.err == kTrRange) j.u("n", tp.sum.n);
    j.close();
    return !j.ovf;
  }
  j.open(); j.b_("ok", true); j.s("tt", "page"); j.u("v", 2); j.u("run", tp.run); j.s("dir", tp.dir ? "close" : "open");
  j.u("off", tp.off); j.u("cnt", tp.cnt); j.b_("last", tp.last); trConst(j);
  j.s("cols", "t_ms,seq,mm,flg,lag");
  trDirFields(j, tp.sum);
  j.arr("rows");
  for (uint16_t i = 0; i < tp.cnt && i < kTrPage; ++i) {
    const TrRow& r = tp.rows[i];
    char t[72];
    snprintf(t, sizeof t, "%s[%lu,%lu,%.3f,%u,%d]", i ? "," : "", (unsigned long)r.t_ms, (unsigned long)r.seq, (double)r.mm, (unsigned)r.flg, (int)r.lag_ms);
    j.raw(t);
  }
  j.endArr();
  j.close();
  return !j.ovf;
}

// tunetrace                        -> summary of both direction records
// tunetrace open|close <off> [run] -> one page of kTrPage rows; run (optional) binds the read to that run id
void Console::cmdTuneTrace(int argc, char** argv) {
  static const char* const kUse = "usage: tunetrace [open|close <offset> [run]]";
  if (argc == 1) {
    app_.getTraceInfo(&ti_);                        // one locked copy; formatting and output run without the lock
    if (tuneTraceInfoJson(ti_, out_, sizeof(out_))) send(out_); else err("reply too long");
    return;
  }
  const bool is_open = !strcmp(argv[1], "open");
  if (argc < 3 || argc > 4 || (!is_open && strcmp(argv[1], "close"))) { err(kUse); return; }
  uint32_t off = 0, run = 0;
  if (!parseDec(argv[2], 9, 999999999ULL, &off)) { err("bad offset"); return; }
  const bool bind = argc == 4;
  if (bind && !parseDec(argv[3], 10, 0xFFFFFFFFULL, &run)) { err("bad run"); return; }
  app_.getTracePage(is_open ? 0 : 1, bind, run, off, &tp_);
  if (tuneTracePageJson(tp_, out_, sizeof(out_))) send(out_); else err("reply too long");
}

// ---------------------------------------------------------------- Main115 MG90 follow-up: current trace (pc_current_trace.h)
namespace {
uint16_t ctRows(const CurrentTraceInfo& i) { return (uint16_t)(i.op ? i.n_pre + i.n_head + i.n_tail + i.n_post : 0); }
const char* ctStateStr(uint8_t s) { return s == kCsRecording ? "recording" : s == kCsPost ? "post" : s == kCsClosed ? "closed" : "idle"; }
const char* ctOutcomeStr(uint8_t o) {   // the same names as status valve.outcome
  static const char* const k[] = {"none", "active", "endpoint", "released", "touch_lost", "watchdog", "stopped", "fault", "pressure_limit", "pressure_lost", "refused",
                                  "output_refused", "start_current", "hard_current", "escape_failed"};   // Main116 v4: escape_failed (not an endpoint)
  return k[o < 15 ? o : 0];
}
// v2 (Main115 LPF delta): the 9-column rows are unchanged; the header gains the LPF view, each page a parallel "lpf" array
void ctIdentity(JW& j, const CurrentTraceInfo& i) { j.u("v", 2); j.u("rev", i.rev); j.u("op", i.op); j.s("state", ctStateStr(i.state)); }
const char* ctVerdictStr(uint8_t v) {
  static const char* const k[] = {"none", "below", "tolerated", "endpoint", "start_current", "hard_current", "invalid_fault", "late"};
  return k[v < 8 ? v : 0];
}
}  // namespace

bool currentTraceInfoJson(const CurrentTraceInfo& i, char* out, size_t cap) {
  static const char* const kKind[] = {"none", "travel", "hold"};
  JW j(out, cap);
  const uint16_t n = ctRows(i);
  j.open(); j.b_("ok", true); j.obj("ctrace"); ctIdentity(j, i);
  j.s("kind", kKind[i.kind <= 2 ? i.kind : 0]); j.s("dir", i.dir > 0 ? "open" : (i.dir < 0 ? "close" : "none")); j.u("on_us", i.on_us);
  j.u("t_req", i.t_req); j.u("t_first", i.t_first); j.u("t_end", i.t_end);
  j.s("outcome", ctOutcomeStr(i.outcome)); j.s("stop", i.outcome == (uint8_t)DirectOutcome::Stopped ? stopStr((StopReason)i.stop) : "none");
  j.s("fault", i.outcome == (uint8_t)DirectOutcome::Fault ? faultStr((Fault)i.fault) : "none"); j.f("end_ma", i.end_ma, 2);
  j.exact("zero_mv", i.zero_mv); j.exact("mv_per_a", i.mv_per_a); j.exact("divider", i.divider); j.u("trip_ma", i.trip_ma); j.b_("zeroed", i.zeroed);
  j.u("rows", n); j.u("pages", (uint32_t)(n + kCtPageRows - 1) / kCtPageRows); j.u("page_rows", kCtPageRows);
  j.u("n_pre", i.n_pre); j.u("n_head", i.n_head); j.u("n_tail", i.n_tail); j.u("n_post", i.n_post);
  j.u("seen", i.seen); j.u("valid", i.valid); j.u("invalid", i.invalid); j.u("tail_dropped", i.tail_dropped); j.u("seq_gaps", i.seq_gaps);
  j.u("ring_drop", i.ring_drop); j.u("replay", i.replay); j.b_("post_done", i.post_done); j.b_("prev_post_cut", i.prev_post_cut);
  j.u("cap_pre", kCtPre); j.u("cap_head", kCtHead); j.u("cap_tail", kCtTail); j.u("cap_post", kCtPost); j.u("period_ms", kCtPeriodMs);
  j.s("cols", "t_ms,seq,pin_mv,ma,flags,dir,us_sel,verdict,part");
  // LPF view (observation only: protection reads the raw sample)
  j.u("lpf_tau_ms", kCtLpfTauMs); j.u("lpf_gap_ms", kCtLpfGapMs); j.s("lpf_of", "abs_ma"); j.s("cols_lpf", "lpf_ma,lpf_st");
  j.f("lpf_at_req_ma", i.lpf_at_req, 2); j.f("lpf_peak_ma", i.lpf_peak, 2); j.f("raw_peak_ma", i.raw_peak, 2);
  j.s("cut_verdict", ctVerdictStr(i.cut_verdict)); j.u("cut_seq", i.cut_seq); j.u("cut_t_ms", i.cut_t); j.f("cut_raw_ma", i.cut_raw, 2); j.f("cut_lpf_ma", i.cut_lpf, 2);
  j.key("cut_lpf_below_trip"); j.raw(!i.cut_verdict || !(i.cut_lpf == i.cut_lpf) ? "null" : (i.cut_lpf < (float)i.trip_ma ? "true" : "false"));
  j.close(); j.close();
  return !j.ovf;
}

bool currentNoiseJson(const CurrentNoiseInfo& o, char* out, size_t cap) {
  JW j(out, cap);
  j.open(); j.b_("ok", true); j.obj("ctrace_spikes"); j.u("v", 2); j.u("srev", o.srev); j.u("read_ms", o.read_ms); j.f("trip_ma", o.trip_ma, 1);
  j.u("lpf_tau_ms", kCtLpfTauMs); j.u("lpf_gap_ms", kCtLpfGapMs); j.b_("lpf_seeded", o.lpf.seeded); j.f("lpf_ma", o.lpf.seeded ? o.lpf.y : NAN, 2);
  j.u("lpf_t_ms", o.lpf.t_ms); j.u("lpf_seq", o.lpf.seq); j.u("lpf_n", o.lpf.n); j.u("lpf_reseeds", o.lpf.reseeds); j.u("lpf_skips", o.lpf.skips);
  j.u("total", o.total); j.u("n", o.n); j.u("cap", kCtSpikeCap); j.b_("open", o.open);
  j.s("cols", "t_start,seq_start,t_last,n,peak_abs_ma,peak_pin_mv,lpf_peak_ma,lpf_cross_n,replay");
  j.arr("ev");
  for (uint8_t k = 0; k < o.n && k < kCtSpikeCap; ++k) {
    const CurrentSpike& e = o.ev[k];
    char lp[24]; if (isfinite(e.lpf_peak)) snprintf(lp, sizeof lp, "%.2f", (double)e.lpf_peak); else snprintf(lp, sizeof lp, "null");
    char t[128];
    snprintf(t, sizeof t, "%s[%lu,%lu,%lu,%u,%.2f,%.9g,%s,%u,%u]", k ? "," : "", (unsigned long)e.t_start, (unsigned long)e.seq_start, (unsigned long)e.t_last,
             (unsigned)e.n, (double)e.peak_abs, (double)e.peak_pin, lp, (unsigned)e.cross_n, e.replay ? 1u : 0u);
    j.raw(t);
  }
  j.endArr();
  j.close(); j.close();
  return !j.ovf;
}

bool currentTracePageJson(const CurrentTracePage& p, char* out, size_t cap) {
  JW j(out, cap);
  if (!p.ok) { j.open(); j.b_("ok", false); j.s("err", "range"); j.u("rows", ctRows(p.info)); j.u("rev", p.info.rev); j.close(); return !j.ovf; }
  j.open(); j.b_("ok", true); j.obj("ctrace_page"); ctIdentity(j, p.info); j.u("page", p.page); j.u("first", p.first); j.u("n", p.n);
  j.arr("rows");
  for (uint16_t k = 0; k < p.n && k < kCtPageRows; ++k) {
    const CurrentTraceRow& r = p.rows[k];
    char ma[24]; if (isfinite(r.ma)) snprintf(ma, sizeof ma, "%.2f", (double)r.ma); else snprintf(ma, sizeof ma, "null");
    char t[112];
    snprintf(t, sizeof t, "%s[%lu,%lu,%.9g,%s,%u,%d,%u,%u,%u]", k ? "," : "", (unsigned long)r.t_ms, (unsigned long)r.seq, (double)r.pin_mv, ma,
             (unsigned)r.flags, (int)r.drive_dir, (unsigned)r.drive_us, (unsigned)r.verdict, (unsigned)r.part);
    j.raw(t);
  }
  j.endArr();
  j.arr("lpf");   // parallel to rows: [filtered magnitude after that sample | null, lpf_st]
  for (uint16_t k = 0; k < p.n && k < kCtPageRows; ++k) {
    const CurrentTraceRow& r = p.rows[k];
    char t[40];
    if (isfinite(r.lpf)) snprintf(t, sizeof t, "%s[%.2f,%u]", k ? "," : "", (double)r.lpf, (unsigned)r.lpf_st);
    else snprintf(t, sizeof t, "%s[null,%u]", k ? "," : "", (unsigned)r.lpf_st);
    j.raw(t);
  }
  j.endArr();
  j.close(); j.close();
  return !j.ovf;
}

// ctrace         -> the header of the latest Manual direct operation's current trace (one bounded locked copy)
// ctrace <page>  -> the header identity + one page of <= 16 rows; a reader keeps a read only when rev is the same on every page
// ctrace spikes  -> the live magnitude filter and the idle spike log (one bounded locked copy; srev for coherence)
void Console::cmdCurrentTrace(int argc, char** argv) {
  if (argc == 1) {
    app_.getCurrentTraceInfo(&ctp_.info);           // formatting and output run without the lock
    if (currentTraceInfoJson(ctp_.info, out_, sizeof(out_))) send(out_); else err("reply too long");
    return;
  }
  if (argc == 2 && !strcmp(argv[1], "spikes")) {
    app_.getCurrentNoise(&cni_);
    if (currentNoiseJson(cni_, out_, sizeof(out_))) send(out_); else err("reply too long");
    return;
  }
  uint32_t page = 0;
  if (argc != 2 || !parseDec(argv[1], 3, 999, &page)) { err("usage: ctrace [page|spikes]"); return; }
  app_.getCurrentTracePage((uint16_t)page, &ctp_);
  if (currentTracePageJson(ctp_, out_, sizeof(out_))) send(out_); else err("reply too long");
}

void Console::cmdStatus(uint32_t now) {
  Snapshot s;
  Settings st;
  RemoteStatus rs;
  InfoStatus in;
  AppDiag dg;
  ProgInfo pi;
  app_.getSnapshot(&s);
  app_.getSettings(&st);
  app_.getRemote(&rs);
  app_.getInfo(&in);
  app_.getDiag(&dg);
  app_.programInfo(&pi);
  JW j(out_, sizeof(out_));
  j.open(); j.b_("ok", true);
  j.s("state", stateStr(s.state)); j.s("source", sourceStr(s.source)); j.s("fault", faultStr(s.fault));
  j.s("last_stop", stopStr(s.last_stop));
  j.obj("p");
  j.f("mmh2o", s.pressure_mmh2o, 1); j.b_("valid", s.pressure_valid); j.age("age_ms", s.pressure_age_ms);
  j.b_("zero_valid", s.zero_valid); j.f("abs_pa", s.pipe_abs_pa, 1); j.b_("atm", s.atm_sensor);
  j.b_("over_limit", false); // compatibility; pressure magnitude has no protective action
  j.close();
  j.f("target", s.target_mmh2o, 1);
  j.obj("i");
  j.f("ma", s.current_ma, 1); j.f("pin_mv", s.cur_pin_mv, 1); j.s("qual", qualStr(s.cur_qual)); j.b_("valid", s.cur_valid);
  j.age("age_ms", s.cur_age_ms); j.f("trip_ma", s.trip_ma, 1);
  j.u("trips_open", s.trips_open); j.u("trips_close", s.trips_close);
  j.b_("blocked_open", s.trip_open_blocked); j.b_("blocked_close", s.trip_close_blocked);
  j.u("prot_open", s.prot_open); j.u("prot_close", s.prot_close);   // Main115: protective start-current blocks (not endpoint trips)
  j.u("refs_open", s.refs_open); j.u("refs_close", s.refs_close);   // Main116: completed endpoint backoffs (committed logical endpoint references)
  j.f("peak_ma", s.peak_ma, 1); j.u("high_detached", dg.high_detached);
  j.close();
  j.obj("servo");
  j.i("us", s.servo_us); j.b_("attached", s.servo_attached); j.i("dir", s.move_dir);
  j.close();
  j.b_("output_enabled", s.output_enabled);
  j.obj("prog");
  j.b_("loaded", s.program_loaded); j.s("name", s.program_name); j.s("phase", phaseStr(s.phase));
  j.u("elapsed_ds", s.elapsed_ds); j.u("duration_ds", s.duration_ds); j.u("delay_left_ds", s.delay_left_ds); j.b_("dirty", pi.dirty);
  j.close();
  j.obj("rec"); j.b_("on", s.recording); j.u("ds", s.rec_elapsed_ds); j.close();
  j.obj("remote");
  j.b_("enabled", rs.enabled); j.b_("paired", rs.paired); j.b_("armed", rs.armed); j.b_("window", rs.window_open);
  j.u("window_left_s", rs.window_left_s); j.b_("preparing", rs.preparing); j.s("sas", rs.sas_ready ? rs.sas : ""); j.s("last", pairStr(rs.last));
  j.u("presses_ok", rs.presses_ok); j.u("rejected", rs.rejected);
  j.close();
  j.b_("sd", s.sd_present);
  j.u("settings_gen", st.generation); j.b_("settings_default", in.settings_default_used);
  j.u("uptime_s", in.uptime_s); j.u("now_ms", s.now_ms);
  j.u("stop_requests", dg.stop_requests);
  j.b_("console_armed", armedNow(now));
  // R22J: request acceptance / progress, separate from model quality and tracking (docs/R22J-COMMAND-EXECUTION.md 6)
  { static const char* const kind[] = {"none", "manual", "program", "tune"};
    static const char* const why[] = {"none", "reservation", "sensor", "identify", "run_ending", "actuator_rest", "endpoint", "program", "current"};
    static const char* const last[] = {"none", "started", "stopped", "no_model", "refused", "replaced"};
    j.obj("cmd"); j.f("t_req", s.target_requested, 1); j.f("t_eff", s.target_effective, 1); j.b_("sat", s.warn_saturated);
    j.s("pend", kind[s.pend_kind <= 3 ? s.pend_kind : 0]); j.s("why", why[s.pend_why <= 8 ? s.pend_why : 0]); j.s("last", last[s.pend_last <= 5 ? s.pend_last : 0]);
    j.s("model", modelSrcStr(s.model_src)); j.u("model_q", s.model_q); j.close(); }   // R22J171: the selected mode's saved tuple
  // Main113: the current / last Manual direct valve operation (read-only). endpoint is true ONLY for this direction's current latch
  // during the operation; watchdog / STOP / protection / touch endings are not endpoints. drive_ms is owner-observed commanded output.
  { const DirectStatus& v = s.valve;
    static const char* const kKind[] = {"none", "travel", "hold"};
    // Main115: start_current / hard_current are protective ends (pc_current.h StartGuard), never endpoints
    // Main116 v4: escape_failed = the endpoint was detected but its required escape was refused / interrupted (bo.st / bo.why): not an endpoint
    static const char* const kOut[] = {"none", "active", "endpoint", "released", "touch_lost", "watchdog", "stopped", "fault", "pressure_limit", "pressure_lost", "refused", "output_refused",
                                       "start_current", "hard_current", "escape_failed"};
    j.obj("valve"); j.u("id", v.id); j.s("kind", kKind[v.kind <= 2 ? v.kind : 0]); j.s("dir", v.dir > 0 ? "open" : (v.dir < 0 ? "close" : "none"));
    j.s("outcome", kOut[(int)v.outcome < 15 ? (int)v.outcome : 0]); j.b_("endpoint", v.outcome == DirectOutcome::Endpoint); if (v.fully_closed) j.b_("fully_closed", true);
    // the latch state and trip counts are the existing i.blocked_* / i.trips_* fields (not repeated: this reply's buffer is shared)
    if (v.filtered_trial) { j.b_("filtered", true); j.u("on_us", v.on_us); }
    j.u("drive_ms", v.drive_ms); j.u("cap_ms", v.cap_ms); j.f("peak_ma", v.peak_ma, 0); j.f("end_ma", v.end_ma, 0);
    j.b_("ran", v.ran); j.u("over_ms", v.over_ms);   // Main115: running evidence / tolerated over-threshold time
    j.s("stop", v.outcome == DirectOutcome::Stopped ? stopStr(v.stop) : "none"); j.close(); }
  // Main116: the latest endpoint backoff (pc_types.h BackoffStatus): context, hit direction, the HAL width, state and why, granted and
  // delivered ms, whether the native alarm ended it (its peak |current| is in valve.peak_ma / i.peak_ma and the ctrace rows: this shared
  // 1536-byte reply keeps its margin)
  { const BackoffStatus& b = s.backoff;
    static const char* const kSt[] = {"none", "pending", "active", "completed", "interrupted", "refused"};
    static const char* const kCx[] = {"none", "direct", "jog", "goal", "run", "tune"};
    static const char* const kWy[] = {"none", "stop", "fault", "release", "pressure", "deadline", "native", "state", "current", "render", "off", "no_effective"};
    static_assert(sizeof(kWy)/sizeof(kWy[0]) == kBwNoEffective+1, "backoff reason labels must match the enum");
    j.obj("bo"); j.u("id", b.id); j.s("ctx", kCx[b.ctx < 6 ? b.ctx : 0]); j.s("hit", b.hit > 0 ? "open" : b.hit < 0 ? "close" : "none"); j.u("us", b.us);
    j.s("st", kSt[b.state < 6 ? b.state : 0]); j.s("why", kWy[b.why < sizeof(kWy)/sizeof(kWy[0]) ? b.why : 0]); j.u("ms", b.ms); j.u("del", b.delivered_ms); j.b_("nat", b.native_end);
#if PC_CORE_MINIMAL
    if(b.ctx!=kBcNone)j.b_("eff",b.effective);
#endif
    if (b.completed_pulse_us) j.u("pulse_us", b.completed_pulse_us);
    j.close(); }
  j.close();
  if (j.ovf) err("reply too long"); else send(out_);
}

void Console::cmdSettings() {
  Settings st;
  app_.getSettings(&st);
  JW j(out_, sizeof(out_));
  j.open(); j.b_("ok", true); j.u("generation", st.generation);
  j.s("controller","hybrid_pid_us_v1");
  for (int i = 0; i < kNKeys; i++) {
    const unsigned char* base = (const unsigned char*)&st + kKeys[i].off;
    switch (kKeys[i].t) {
      case KF: { float v; memcpy(&v, base, sizeof v); j.f(kKeys[i].name, v, 3); break; }
      case KB: j.b_(kKeys[i].name, *(const bool*)base); break;
      case KU8: j.u(kKeys[i].name, *(const uint8_t*)base); break;
      case KU16: { uint16_t v; memcpy(&v, base, sizeof v); j.u(kKeys[i].name, kKeys[i].off==offsetof(Settings,esc_ms)?escMsEffective(v):v); break; }
    }
  }
  // R21A speed tuple: us = PWM offset from neutral (not RPM). Untuned coefficients read as null, like the PID tuple.
  j.b_("spd_valid",st.spd.valid);
  j.exact("spd_kp",st.spd.valid?st.spd.kp:NAN);j.exact("spd_ki",st.spd.valid?st.spd.ki:NAN);j.exact("spd_kd",st.spd.valid?st.spd.kd:NAN);
  j.exact("spd_gain_mmh2o_per_s_per_us",st.spd.valid?st.spd.gain:NAN);j.exact("spd_tau_s",st.spd.valid?st.spd.tau_s:NAN);j.exact("spd_dead_s",st.spd.valid?st.spd.dead_s:NAN);
  j.u("spd_open_us",st.spd.open_us);j.u("spd_close_us",st.spd.close_us);
  // R22J171: provenance of each saved tuple and its identification quality (kTq*), start-offset evidence per direction
  j.s("spd_src",modelSrcStr(st.spd_src));j.u("spd_q",st.spd_q);
  j.u("spd_model_origin",st.spd.model_origin);j.u("spd_delay_origin",st.spd.delay_origin);j.u("control_law",st.spd.law);j.u("settings_codec",7);
  j.s("spd_open_src",offSrcStr(offSrc(st.spd_off,0)));j.s("spd_close_src",offSrcStr(offSrc(st.spd_off,1)));
  j.s("esc_src",app_.escSource());   // Main121: sidecar or fallback provenance; esc_ms above is the effective value.
  j.close();
  if (j.ovf) err("reply too long"); else send(out_);
}

void Console::cmdSet(int argc, char** argv) {
  if (argc != 3) { err("usage: set <key> <value>"); return; }
  const SetKey* k = nullptr;
  for (int i = 0; i < kNKeys; i++) if (!strcmp(argv[1], kKeys[i].name)) { k = &kKeys[i]; break; }
  if (!k) { err("unknown key"); return; }
  Settings st;
  app_.getSettings(&st);
  unsigned char* base = (unsigned char*)&st + k->off;
  switch (k->t) {
    case KF: { float v; if (!parseFloat(argv[2], &v)) { err("bad value"); return; } memcpy(base, &v, sizeof v); break; }
    case KB: { bool v; if (!parseBool(argv[2], &v)) { err("bad value"); return; } *(bool*)base = v; break; }
    case KU8: { unsigned long v; if (!parseUInt(argv[2], 255, &v)) { err("bad value"); return; } *(uint8_t*)base = (uint8_t)v; break; }
    case KU16: {
      unsigned long v=0;
      const bool escape_off=k->off==offsetof(Settings,esc_ms)&&!strcmp(argv[2],"off");
      if (!escape_off&&!parseUInt(argv[2],65535,&v)) { err("bad value"); return; }
      if (PC_CORE_MINIMAL && k->off==offsetof(Settings,esc_ms) && v==0) { err("endpoint retreat always enabled"); return; }
      const uint16_t w=(uint16_t)v; memcpy(base,&w,sizeof w); break;
    }
  }
  // Retain both existing Console names as aliases of the single setting.
  if (k->off == offsetof(Settings, target_max_mmh2o)) st.display_max_mmh2o = st.target_max_mmh2o;
  if (k->off == offsetof(Settings, display_max_mmh2o)) st.target_max_mmh2o = st.display_max_mmh2o;
  const SetResult r = app_.applySettings(st);
  if (r == SetResult::Ok) {
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.s("key", k->name); j.s("value", argv[2]); j.close(); send(out_);
  } else if (r == SetResult::Busy) err("busy (running)");
  else if (r == SetResult::Range) err("range");
  else err("io");
}

void Console::cmdProg(int argc, char** argv, uint32_t now) {
  if (argc < 2) { err("usage: prog list|load|start|info"); return; }
  const char* sub = argv[1];
  if (!strcmp(sub, "list")) {
    if (argc > 4) { err("usage: prog list [dir] [offset]"); return; }
    const char* dir = "";
    unsigned long off = 0;
    if (argc >= 3) dir = argv[2];
    if (argc == 4 && !parseUInt(argv[3], 100000, &off)) { err("bad offset"); return; }
    ProgramEntry page[8];
    int total = 0;
    const int n = app_.listPrograms(dir, (int)off, page, 8, &total);
    if (n < 0) { err("no sd"); return; }
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.s("dir", dir); j.u("offset", (uint32_t)off); j.u("total", (uint32_t)(total < 0 ? 0 : total));
    j.arr("items");
    for (int i = 0; i < n; i++) {
      j.elemObj(); j.s("n", page[i].name); j.b_("dir", page[i].is_dir); j.u("size", page[i].size); j.close();
    }
    j.endArr(); j.close();
    if (j.ovf) err("reply too long"); else send(out_);
    return;
  }
  if (!strcmp(sub, "load")) {
    if (argc != 3) { err("usage: prog load <name>"); return; }
    const FileResult r = app_.loadProgram(argv[2]);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", r == FileResult::Ok); if (r != FileResult::Ok) j.s("err", fileStr(r)); j.close(); send(out_);
    return;
  }
  if (!strcmp(sub, "start")) {
    if (argc != 2) { err("usage: prog start"); return; }
    if (!needArm(now)) return;
    startResultReply(app_.startProgramAt(line_epoch_));
    return;
  }
  if (!strcmp(sub, "info")) {
    ProgInfo pi;
    app_.programInfo(&pi);
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.b_("loaded", pi.loaded); j.s("name", pi.name); j.b_("dirty", pi.dirty); j.b_("valid", pi.valid);
    j.u("duration_ds", pi.duration_ds); j.u("delay_ds", pi.delay_ds); j.u("source", pi.source); j.close(); send(out_);
    return;
  }
  if (!strcmp(sub, "inspect")) {
    if (argc != 2) { err("usage: prog inspect"); return; }
    uint8_t* const pkt = reinterpret_cast<uint8_t*>(frag_);
    static_assert(sizeof(frag_) >= kProgramFileSize, "inspect packet staging");
    ProgInspect pi;
    const InspectResult r = app_.inspectProgram(pkt, sizeof(frag_), &pi);
    if (r != InspectResult::Ok) {
      err(r == InspectResult::NotLoaded ? "not loaded" : r == InspectResult::EditPending ? "edit pending"
          : r == InspectResult::Busy ? "busy" : "invalid");
      return;
    }
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", true); j.u("v", 1); j.s("fmt", "pcpg-v2"); j.u("len", (uint32_t)kProgramFileSize);
    j.u("pub", pi.pub); j.u("epoch", pi.epoch); j.s("name", pi.name); j.b_("valid", true); j.b_("dirty", pi.dirty);
    j.b_("running", pi.running); j.u("source", pi.source); j.u("duration_ds", pi.duration_ds); j.u("delay_ds", pi.delay_ds);
    j.u("count", pi.count);
    static const char kHex[] = "0123456789abcdef";
    j.key("pcp"); j.ch('"');
    for (size_t i = 0; i < kProgramFileSize; i++) { const char t[3] = {kHex[pkt[i] >> 4], kHex[pkt[i] & 15], 0}; j.raw(t); }
    j.ch('"');
    j.close();
    if (j.ovf) err("reply too long"); else send(out_);
    return;
  }
  err("usage: prog list|load|start|info");
}

void Console::cmdPair(int argc, char** argv) {
  if (argc < 2) { err("usage: pair open|confirm yes|no|cancel"); return; }
  if (!strcmp(argv[1], "open")) {
    const bool ok = app_.pairOpen();
    JW j(out_, sizeof(out_));
    j.open(); j.b_("ok", ok); if (!ok) j.s("err", "cannot open (no link / running / already open)"); j.close(); send(out_);
    return;
  }
  if (!strcmp(argv[1], "confirm")) {
    if (argc != 3 || (strcmp(argv[2], "yes") && strcmp(argv[2], "no"))) { err("usage: pair confirm yes|no"); return; }
    app_.pairConfirm(!strcmp(argv[2], "yes"));          // 사용자 명시 입력으로만
    okSimple();
    return;
  }
  if (!strcmp(argv[1], "cancel")) { app_.pairCancel(); okSimple(); return; }
  err("usage: pair open|confirm yes|no|cancel");
}

void Console::emitStream(uint32_t now) {
  Snapshot s;
  app_.getSnapshot(&s);
  JW j(out_, sizeof(out_));
  j.open(); j.b_("ok", true); j.b_("stream", true); j.u("t", now);
  j.s("st", stateStr(s.state)); j.f("p", s.pressure_mmh2o, 1); j.b_("pv", s.pressure_valid); j.f("tg", s.target_mmh2o, 1);
  j.f("ma", s.current_ma, 1); j.s("iq", qualStr(s.cur_qual)); j.i("us", s.servo_us); j.i("dir", s.move_dir);
  j.b_("bo", s.trip_open_blocked); j.b_("bc", s.trip_close_blocked); j.s("ph", phaseStr(s.phase)); j.u("el", s.elapsed_ds);
  j.close();
  if (!j.ovf) send(out_);
}

}  // namespace pc
