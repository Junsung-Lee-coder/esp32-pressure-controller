// pc_engine.h -- 펄스-정착 밸브 제어 엔진 (포터블 C++11, 힙/예외/RTTI 없음).
//
// 스레딩 계약:
//   * requestStop() 만 모든 스레드/태스크에서 임의 시점에 호출 가능 (락 없음, std::atomic + 출력 게이트).
//   * 나머지 모든 메서드(tick/onPressure/onCurrent/start*/jog/cal/getSnapshot/...)는 엔진 소유 락(App 의 상태 락)
//     아래에서 한 번에 한 스레드만 호출한다. 엔진 자체는 락을 갖지 않는다.
//   * 구동기 쓰기는 tick() 과 requestStop() 에서만 일어난다 (start/jog 는 상태만 바꾸고 첫 펄스는 다음 tick 에서 인가).
// 불변식:
//   * 생성자는 아무것도 구동하지 않는다. begin() 은 servoUs(0)(분리)만 쓴다.
//     output_enabled=false 이면 begin()/stop 포함 어떤 경로도 Actuator 를 호출하지 않는다 (GPIO21 이 백라이트와 겹칠 수 있음).
//   * 전류 트립은 오류가 아니라 방향성 끝점 정보다: 유효하고 준비된 필터 전류 절댓값과 경로별 보호 기준으로 판단한다.
//     Main115 exception, Manual direct operations only (startDirect): the same first over-threshold sample still cuts the output (the
//     shipped StartPolicy tolerates nothing), but it is credited as the endpoint only after running evidence; before that it is a
//     protective start current (pc_current.h StartGuard, DirectOutcome::StartCurrent). Run / Tune / Goal / the console jog are unchanged.
//   * 저장소(SD/NVS) 호출 금지.
#pragma once
#define PC_PRESSURE_PARAMS257 1
#define PC_PRESSURE_GATE256 1
// R22E: output observability (pc_hal.h OutputObs / Fault::Output), seek working-region loss re-entry (kTdPlateau / kTdNoReverse),
// one-shot valve drive record (JogStatus). Tests guard R22E-only assertions with this marker.
#define PC_R22E_DRIVE_PATH 1
#define PC_MAIN113_DIRECT_VALVE 1   // Main113: Manual direct valve operation (startDirect / Snapshot::valve). Tests guard API-level checks with it.
#define PC_MAIN115_START_POLICY 1   // Main115: startup current vs. endpoint for the direct operations (pc_current.h StartPolicy / StartGuard)
#define PC_R22F_QUIET_ACQ 1   // R22F: ordered rate-settle sample consumption, acquisition discriminators, gap/unsupported labels
#define PC_R22H_POSTCOMPUTE 1 // R22H: a rate plan staled by its own tick's work waits detached for newer readings (rateDefer/ratePendTick)
#include <atomic>
#include "pc_current.h"
#include "pc_filtered_endpoint.h"
#include "pc_current_trace.h"
#include "pc_pid.h"
#include "pc_rate.h"
#include "pc_hal.h"
#include "pc_qualification.h"
#include "pc_types.h"
#include "pc_profile.h"
#include "pc_ui_backend.h"
#include "pc_tune_trace.h"
#include "pc_tune_diag.h"

namespace pc {

static const uint32_t kPressureFreshMs = 300;    // 압력 샘플 신선도
static const uint32_t kCurrentFreshMs = 100;     // 전류 샘플 신선도
static const uint32_t kPressureFaultMs = 3000;   // 압력 이상 지속 한계 (명세 13장)
static const int kPressureFailMax = 10;          // 연속 실패 샘플 한계 (seq 단위)
static const uint32_t kStopHoldMs = 300;         // 정지 후 중립 유지 시간, 이후 분리
static const uint32_t kCutoffHoldMs = kStopHoldMs + 20;   // R22J195: the cutoff's own neutral hold, one PWM period past the owner's so a live owner detaches first
static const uint32_t kHardPulseCapMs = 1000;    // 설정과 무관한 펄스 길이 절대 상한 (jog / PID Run / goal quantum). R13 autotune drives: Engine::kSeekBurstCapMs
static const uint32_t kCalTimeoutMs = 15000;
static const int kCalSamples = 10;
static const float kCalPressureSpreadPa = 30.0f;   // 영점 peak-to-peak 한계
static const float kCalCurrentSpreadMv = 40.0f;    // (ADC 핀 전압 기준)

struct CalResult {
  CalKind kind = CalKind::None;
  float value = 0.0f;       // PressureZero: Pa (영점 오프셋), CurrentZero: mV (센서 전압 기준 영점)
  float spread = 0.0f;
  uint32_t epoch = 0, operation = 0; // captured by the actual accepted acquisition
};

class Engine {
 public:
  Engine(Actuator& act, bool output_enabled);
  // Auto Tune search ladder (the single reachable Tune route, pc_simple_tune.inc). Pure policy: nominal rungs 50, 100, 200, ... ms,
  // alternating excitation direction, each only after the previous rung was judged without a qualifying response. A next rung >= kAlignLadderCeilingMs is refused without that
  // pulse and without wrap. This is a single-pulse POLICY ceiling, not a wake/wall/watchdog bound; every inherited native bound
  // (kSeekBurstCapMs, kSeekDriveCapMs, kGoalDriveCapMs, kAlignStepsMax, kAlignWallMs, lease/freshness, STOP/epoch, current) still
  // applies at each rung and may end the ladder earlier.
  static const uint32_t kAlignLadderFirstMs=50, kAlignLadderCeilingMs=3000;
  static constexpr bool alignLadderNominalBelowCeiling(uint32_t proposed_ms){return proposed_ms<kAlignLadderCeilingMs;}
  enum AlignLadderStep : uint8_t { kLadderNext=0, kLadderCeiling=1, kLadderOverflow=2, kLadderInvalid=3 };
  static AlignLadderStep alignLadderNext(uint32_t nominal,uint32_t* next){
    *next=0;
    if(nominal<kAlignLadderFirstMs)return kLadderInvalid;
    if(nominal>0xFFFFFFFFu/2u)return kLadderOverflow;   // never wrap
    const uint32_t n=nominal*2u;
    if(!alignLadderNominalBelowCeiling(n))return kLadderCeiling;
    *next=n;return kLadderNext;
  }
  enum AlignLadderEnd : uint8_t { kAlEndNone=0, kAlEndBaseline, kAlEndResponse, kAlEndNotFlat, kAlEndCarrier, kAlEndIneligible,
    kAlEndStaging, kAlEndPolicyCeiling, kAlEndPolicyOverflow, kAlEndNativeBurstCap, kAlEndNativeDriveCap, kAlEndNativeGoalCap,
    kAlEndNativeSteps, kAlEndNativeWall, kAlEndProtection };
  static const uint8_t kAlignLadderRungs=8;   // diagnostic capacity retained; the 3 s policy permits six doubling rungs (50..1600)
  struct AlignLadderDiag {
    uint8_t legs=0,end=kAlEndNone;
    uint32_t nominal[kAlignLadderRungs]={},delivered[kAlignLadderRungs]={};   // published session (nominal) and commanded delivered ms
    int8_t direction[kAlignLadderRungs]={};
    float delta[kAlignLadderRungs]={};
    uint32_t drive_rows[kAlignLadderRungs]={},drive_span[kAlignLadderRungs]={}; // attributed live-selection current rows and their span (ms)
    uint32_t refused_next=0,cumulative=0,preparing=0;
  };
  AlignLadderDiag alignLadderDiag() const {return al_ladder_;}

  // --- 수명/설정 (락 아래) ---
  void begin(uint32_t now_ms, const Settings& s);      // STOPPED + 분리. 아무것도 움직이지 않는다.
  bool setSettings(const Settings& s);                 // Run/Jog/Cal 중이면 false
  const Settings& settings() const { return s_; }

  // --- 센서 푸시 (락 아래; 센서 태스크는 App::onPressure/onCurrent 로) ---
  void onPressure(const PressureSample& p);
  void pressureObservationLost(); // App discarded a posted acquisition
  void onCurrent(const CurrentSample& c);

  // --- 제어 (락 아래, 10 ms 주기 권장) ---
  void tick(uint32_t now_ms);

  // --- 정지 (임의 스레드, 락 없음) ---
  void requestStop(StopReason why);
  void maintenance(bool on) { maintenance_.store(on); requestStop(PC_CORE_MINIMAL?StopReason::Calibration:StopReason::User); }
  bool maintenance() const { return maintenance_.load(); }
  // Registration is a stopped-only output inhibit, not a STOP/epoch side effect.
  void pairingHold(bool on) { pairing_hold_.store(on);act_.controlReservation(pairing_hold_.load()||render_hold_.load()||storage_hold_.load()||recovery_hold_.load()||qualification_hold_.load()); }
  void renderHold(bool on) { render_hold_.store(on);act_.controlReservation(pairing_hold_.load()||render_hold_.load()||storage_hold_.load()||recovery_hold_.load()||qualification_hold_.load()); }
  void recoveryHold(bool on) { recovery_hold_.store(on);act_.controlReservation(pairing_hold_.load()||render_hold_.load()||storage_hold_.load()||recovery_hold_.load()||qualification_hold_.load()); }
  void storageHold(bool on) { storage_hold_.store(on);act_.controlReservation(pairing_hold_.load()||render_hold_.load()||storage_hold_.load()||recovery_hold_.load()||qualification_hold_.load()); }
  bool stopPending() const { return stop_pending_.load(std::memory_order_acquire); }
  bool storageHeld() const { return storage_hold_.load(); }
  // Caller holds the App owner lock. STOP's fetch_add on this SAME atomic and
  // this no-op RMW have one modification order. No I/O, wait, IRQ mask or arm.
  bool admitSettingsCommit(uint32_t epoch) {
    uint32_t requests=stop_requests_.load(std::memory_order_seq_cst);
    if(epoch!=inputEpoch()||stopPending()||!storageHeld()||state_!=RunState::Stopped||
       (PC_CORE_MINIMAL&&act_.controlNeutralPending()))return false;
    return stop_requests_.compare_exchange_strong(requests,requests,std::memory_order_seq_cst);
  }
  uint32_t tuneRunId() const { return td_.run_id; }

  // --- 명령 (락 아래) ---
  bool ackFault();                                           // 시작하지 않는다
  StartResult startManual(float target_mmh2o, uint32_t now_ms);
  StartResult startManual(float target_mmh2o, uint32_t now_ms, uint32_t epoch);
  SetResult setTarget(float target_mmh2o);                   // 정지 중엔 값만 저장, 수동 Run 중 변경, 프로그램 중 Busy
  StartResult startProgram(const ProgramData& p, uint32_t now_ms);   // 300점 사본을 엔진이 가짐
  StartResult startProgram(const ProgramData& p, uint32_t now_ms, uint32_t epoch);
  // R22J142 Program lifecycle (docs/R22J-COMMAND-EXECUTION.md 9). alignProgram: the start gates of startProgram, then Run with the program
  // held at its evaluator value for t = 0 (phase Ready, clock 0, kPlAlign); startProgram on that state begins the clock once. The natural end
  // holds the terminal value (phase Done, clock frozen, kPlEndHold); ackProgramDone re-prepares t = 0 (kPlRearm, clock 0), never a Start.
  StartResult alignProgram(const ProgramData& p, uint32_t now_ms, uint32_t epoch);
  bool ackProgramDone(uint32_t now_ms, uint32_t epoch);
  // START-only remote: at the natural-end hold ONE start runs the same program again from t = 0 in this run -- the existing
  // acknowledgement (t = 0 re-prepared) and the existing Start of that state, only when that Start's own gates admit it now.
  StartResult restartProgram(const ProgramData& p, uint32_t now_ms, uint32_t epoch);
  uint8_t progLife() const { return state_ == RunState::Run && source_ == RunSource::Program ? prog_life_ : (uint8_t)kPlNone; }
  uint32_t progSerial() const { return prog_serial_; }
  StartResult jog(Dir d, uint16_t ms, uint32_t now_ms);
  StartResult jog(Dir d, uint16_t ms, uint32_t now_ms, uint32_t epoch);
  // R12 pressure-goal approach: drive in direction d until a fresh measured gauge sample reaches target (close: <=, open: >=),
  // in output quanta of min(pulse_max_ms, kHardPulseCapMs), each followed by a neutral/detached gap and a fresh post-quantum
  // re-evaluation. Runs in RunState::Jog (every Run/Jog/Cal interlock applies), needs no PID and never starts normal control.
  StartResult startGoal(Dir d, float target_mmh2o, uint32_t drive_budget_ms, uint32_t now_ms, uint32_t epoch);
  void goalStatus(GoalStatus* out) const { *out = goal_; }
  // R22E: the last one-shot valve drive and the latest servo output evidence (register / on-chip pad-input, see pc_hal.h)
  void jogStatus(JogStatus* out) const { *out = jog_st_; }
  bool outputEvidence(OutputObs* o) const { if (!o || !out_have_) return false; *o = out_last_; return true; }
  bool goalActive() const { return goal_active_; }
  static const uint32_t kGoalDriveCapMs = 60000;    // per run: commanded output time, sized for tens-of-seconds valve travel
  static const uint32_t kGoalGapMs = 100;           // neutral/detached dwell between quanta (plus one fresh post-quantum sample)
  static const uint32_t kGoalWallSlackMs = 5000;    // wall watchdog = 2 x drive budget + this
  static constexpr float kGoalAwayMm = 10.0f;       // fresh sample this far beyond the start, away from the goal, ends the run
  // Main113 direct valve operation of the Manual screen (pc_types.h DirectStatus). From Stopped only (the App ends a replaced
  // operation first); RunState::Jog, so every Run/Jog interlock, STOP/epoch, current health and freshness and the directional endpoint
  // latch apply. Open also needs a fresh usable gauge for its whole duration. No PID, model or tuning quality
  // is consulted. Output goes ONLY through the native finite lease (Actuator::normalPublish): one continuous directional width
  // neutral +/- min(spd_max_us, pulse_us) (output-only invert mapping; Main116 removed the Main114 full-travel-Close-only HAL end width:
  // the HAL end width is used only by the endpoint backoff, see backoffUs), renewed every tick for at most
  // min(pulse_max_ms, kHardPulseCapMs, current freshness left, [Open] pressure freshness left, [Hold] touch lease left, watchdog left),
  // so a stalled control task, GUI task or touch source ends the output natively.
  //   Travel: ends at this direction's trip_ma endpoint latch (outcome Endpoint; Main116: after its one endpoint backoff), STOP/Back/epoch,
  //   a protection, or the watchdog.
  //   Main115: an over-threshold current before running evidence ends it as StartCurrent (or HardCurrent at a qualified ceiling): the same
  //   cut and directional block, not an endpoint. With a qualified StartPolicy a startup transient that settles is ridden through and the
  //   endpoint needs dwell_ms of sustained over-threshold current; the shipped policy is unqualified (all zero: nothing is tolerated).
  //   Hold: additionally needs a GUI touch renewal (renewDirect) at least every kDirectTouchLeaseMs; endDirect = the touch ended.
  //   Main116 v3: that ends the ordinary held drive only. Once this operation's endpoint is earned, its autonomous escape (backoffTick)
  //   runs to its own fixed native deadline whatever the touch does; STOP / epoch / fault still end it.
  // Watchdog (documented before qualification): kDirectDriveCapMs of observed directional output, or kDirectWallMs after the request.
  // Source context: the existing Goal output budget kGoalDriveCapMs (60000 ms, "sized for tens-of-seconds valve travel") is a source
  // limit, not full-stroke evidence; no full stroke of this valve has been measured. The travel watchdog is twice it, with the Goal's
  // own wall slack; it ends an operation whose endpoint current never appears (e.g. a current path that never reaches trip_ma) and
  // reports it unconfirmed. It is not a stroke time, a position or permission for blind pulsing.
  StartResult startDirect(uint8_t kind, Dir d, uint32_t now_ms, uint32_t epoch);
  StartResult directCheck(Dir d, uint32_t now_ms, uint8_t kind = kDkNone); // preflight only; no replacement or drive
  bool renewDirect(uint32_t id, uint32_t now_ms, uint32_t epoch);   // Hold: a fresh touch renewal -> lease now + kDirectTouchLeaseMs
  bool endDirect(uint32_t id, uint32_t now_ms, bool lost);           // Hold: the touch ended (lost: went stale); the next tick retires the output
  bool directActive() const { return direct_on_; }
  bool directDrive() const { return direct_on_ && state_ == RunState::Jog; }
  uint8_t directKind() const { return direct_on_ ? direct_.kind : (uint8_t)kDkNone; }
  int8_t directDir() const { return direct_on_ ? direct_.dir : 0; }
  uint32_t directId() const { return direct_.id; }
  void directStatus(DirectStatus* out) const { *out = direct_; }
  // Main115: the startup / end-stop policy of the direct operations. Refused (false, nothing changed) unless startPolicyValid at the current
  // trip_ma. Setting it refills both directions' startup budgets. Nothing in the firmware calls the setter: kStartPolicyUnqualified is used.
  bool setStartPolicy(const StartPolicy& p);
  StartPolicy startPolicy() const { return sp_; }
  static const uint32_t kDirectDriveCapMs = 2u * kGoalDriveCapMs;                // 120000 ms commanded directional output
  static const uint32_t kDirectWallMs = kDirectDriveCapMs + kGoalWallSlackMs;   // 125000 ms from the request
  static const uint32_t kDirectTouchLeaseMs = 250;                              // Hold: GUI touch renewal lease
  StartResult startCal(CalKind k, uint32_t now_ms);
  StartResult startCal(CalKind k, uint32_t now_ms, uint32_t epoch);
  void cancelCal();
  StartResult startAutotune(float target, uint32_t now, uint32_t epoch);
  // R22J: the same start, recording the request only when it starts (an accepted waiting request is retried every tick)
  StartResult startAutotuneQuiet(float target, uint32_t now, uint32_t epoch);
  const TuneStatus& tune() const { return tune_; }
  bool tuning() const { return tune_active_; }
  bool quietOutput();
  bool detachForService();
  // Unified normal OFF is safe to render even with neutral PWM attached. The
  // native reservation still inhibits every new ON/direction/reverse edge.
  bool waveformRender() const { return !tune_active_ && !goal_active_ && state_==RunState::Run; }
  // Main113: a direct valve operation is admitted like contDrive: its renewals continue through the reservation, a new edge waits.
  // Main116: never while an endpoint backoff is pending or active (a reservation would hold back its one native edge)
  bool renderSafe() const { return !backoffActive() && (waveformRender() || (move_dir_==0 && !jog_pending_ && ctl_!=C_PULSE) || contDrive() || directDrive()); }
  // Main116 endpoint backoff (see backoffBegin in pc_engine.cpp): pending (waiting for the GUI paint in progress to end; v4: no timeout) or
  // driving. v4: while true the App refuses ordinary operation requests Busy and the GUI ignores every touch but STOP.
  bool backoffActive() const { return bo_active_ || bo_pending_; }
#if PC_CORE_MINIMAL
  uint32_t retreatSerial() const { return bo_serial_; }
#endif
  void backoffStatus(BackoffStatus* out) const { *out = bo_st_; }
  static const uint32_t kBackoffMs = 500;            // Jun: "0.5초" -- Main121: the MAXIMUM of the configurable esc_ms (and its legacy value)
  // R22J171: a normal speed-mode Run drive (Manual/Program; not Tune, Goal, Jog or Cal) that is held by fresh renewals. Its renewals
  // continue through a GUI render reservation (the reservation still blocks every new drive edge), so the display is not frozen for
  // the length of a continuous drive and the drive is not cut to let the display paint.
  bool contDrive() const { return !tune_active_ && !goal_active_ && state_ == RunState::Run && ctl_ == C_PULSE && move_dir_ != 0; }
  // R22J171: a saved LIMITED candidate says so (its quality bits are saved with it: Settings::spd_q / pid_q)
  void tuneSaveCancelled(){tune_.phase=TunePhase::Cancelled;tune_.persistence=0;tune_.message="중단됨 · 저장 기록 유지";td_.apply=0;td_.rev++;}
  void tuneStorageOutcome(uint8_t persistence,bool stopped) {
    tune_.persistence=persistence;
    if(stopped)tune_.phase=TunePhase::Cancelled;
    tune_.message=persistence==2?(stopped?"정지 중 저장 확인 · 자동 재시작 없음":(tune_.limited?"제한값 저장됨 · 읽기검증/CRC 확인":"측정값 저장됨 · 읽기검증/CRC 확인")):
      persistence==5?"저장 오류 · 새 값 확인 · 자동 재시작 없음":
      persistence==4?"저장 상태 불명 · 재확인 필요":"저장 오류 · 이전 값 확인";
    td_.apply=persistence==2?1:2;td_.rev++;
  }
  void tuneSaved(bool ok) { tuneStorageOutcome(ok?2:3,false); }
  // Outcome projection of the explicit Tune preparation record, not a fit.
  void tunePreparedStorage(const Settings& s,uint8_t persistence,bool stopped) {
    tune_.generation=s.generation;
    tune_.period_ms=s.spd_period_ms;tune_.max_us=pressurePwmMax(s);
    tune_.spd_candidate=s.spd;tune_.coeff_src=s.spd_src;tune_.quality=s.spd_q;
    tune_.off_src=s.spd_off;tune_.limited=(s.spd_q&kTqLimited)!=0;
    tuneStorageOutcome(persistence,stopped);
  }
  // R7 read-only evidence: locked copy (caller holds the App state lock); derived fields are computed on the copy only.
  void fillTuneDiag(TuneDiag* out) const;
  // R10 read-only early-response trace (caller holds the App state lock): bounded summaries / one page copy, never the whole record.
  void fillTraceInfo(TuneTraceInfo* out) const;
  void fillTracePage(int dir, bool bind, uint32_t run, uint32_t off, TuneTracePage* out) const;
  // R22 read-only rate-stage rows (caller holds the App state lock): one bounded page copy from the owner-provided block.
  void fillRatePage(int page, RatePage* out) const;
  // R22B read-only variogram summary of the current/last run (caller holds the App state lock): one bounded copy.
  void fillVgPage(VgPage* out, int page = -1) const;   // R22C: page >= 0 adds one page of long-horizon model points
  // R10B: the trace block is owner-provided storage (see pc_tune_trace.h), not a member. Binds `mem` once, only while Stopped and no run is
  // recorded; refuses null, an already bound or non-pristine block, and any second attach. Without storage startAutotune is refused
  // (request stage trace_storage) before anything is driven, and the trace reads report no data. Never allocates.
  bool attachTraceStorage(TuneTrace* mem);
  bool traceStorage() const { return tr_ != 0; }
  void noteTuneRequest(uint32_t now, float target, StartResult r, uint8_t stage, const char* why) { tdRequest(now, target, r, stage, why); }
  void clearDone();                                          // phase Done -> None
  // R22J (docs/FIRMWARE-RULES.md, docs/R22J-COMMAND-EXECUTION.md): why the latest start call did not start (kSw*). The App keeps an
  // accepted request waiting on the waitable reasons and refuses only on STOP / security / protection / hardware ones.
  enum StartWhy : uint8_t { kSwNone = 0, kSwHold, kSwSensor, kSwRunning, kSwActuatorRest, kSwEndpoint, kSwUntuned, kSwCurrentTrip,
    kSwRoom, kSwProgram,   // waitable: above (reservation .. program content absent)
    kSwStop, kSwFault, kSwOutput, kSwButton, kSwTarget, kSwSettings, kSwTrace, kSwOneShot, kSwCutoff };   // refusal kept
  uint8_t lastStartWhy() const { return start_why_; }
  void markTunePending() { td_.req_result = (uint8_t)StartResult::Pending; td_.rev++; }   // keeps the request's stage / reason
  // R22J: end the current run because a newer accepted request replaces it: the normal neutral/detach and rest,
  // StopReason::Replaced, no STOP request counted (the replacing request is not revoked); a Review result is kept.
  void endForReplacement(uint32_t now);
  bool tuneRoomNeeded(float t) const;   // R22J: the gauge is above the Tune envelope (target + kTuneOverMinMm in speed mode)
  void noteRequest(float requested, float effective) { req_target_ = requested; eff_target_ = effective; warn_sat_ = requested != effective; }
  // R22J195 optional Manual time limit, RAM only, default off. The option only ever reaches the NEXT start: a running deadline is fixed.
  bool cutoffObs(CutoffObs* o) { return act_.cutoffObs(o); }

  // --- 읽기 (락 아래) ---
  void getSnapshot(Snapshot* out, uint32_t now_ms) const;
  const CalStatus& cal() const { return cal_; }
  bool calResultMatches(const CalResult& r) const { return r.operation==cal_serial_&&r.epoch==inputEpoch()&&!stopPending()&&state_==RunState::Stopped; }
  bool takeCalResult(CalResult* out);                        // 완료 결과를 한 번만 넘김
  StartResult pressureReady(uint32_t now_ms) const;          // Ok / NoPressure / NoZero (녹화 시작 조건용, 상태 불변)
  const char* lastRefusal() const { return refusal_; }       // 직전 거절 사유(정적 문구)
  RunState state() const { return state_; }
  // 어느 스레드에서나 락 없이 읽는다. Run/Jog/Cal 이면 true: 시작 직후(첫 펄스는 다음 tick)부터
  // 정지 요청이 tick 에서 반영될 때까지 포함한다. output_enabled/중립 attach 와는 무관.
  bool outputActive() const { return output_active_.load(std::memory_order_acquire); }
  RunSource source() const { return source_; }
  Fault fault() const { return fault_; }
  float manualTarget() const { return manual_target_; }
  bool outputEnabled() const { return out_en_; }

  // --- 진단 (임의 스레드에서 읽어도 안전한 것만 atomic) ---
  uint32_t stopEpoch() const { return stop_epoch_.load(std::memory_order_acquire); }  // 정지/완료/오류마다 증가
  // Request-time generation as well as owner-applied stops/faults/completion.
  uint32_t inputEpoch() const { return stop_requests_.load(std::memory_order_acquire) + stopEpoch(); }
  uint32_t stopRequests() const { return stop_requests_.load(std::memory_order_relaxed); }
  uint32_t highDetached() const { return ep_.highDetached(); }
  uint32_t currentDropped() const { return cur_dropped_; }
  // Main115 MG90 follow-up: the Manual direct operation's current trace (read side only; caller holds the App state lock)
  const CurrentTrace& currentTrace() const { return ctrace_; }
  // Main115 LPF delta: the live magnitude filter and the idle spike log (read side only; caller holds the App state lock)
  void currentNoise(CurrentNoiseInfo* o) const { ctrace_.noise(o); o->trip_ma = s_.trip_ma; }
  uint32_t pressureRefusedBlocked() const { return refused_blocked_; }
  bool stopButtonDown() const { return btn_down_; }

  // 시험 전용 훅 (펌웨어 null): 1 = output gate 직전, 2 = start 검증 후 상태 적용 직전.
  typedef void (*DebugHook)(void* ctx, int point);
  void setDebugHook(DebugHook h, void* ctx) { hook_ = h; hook_ctx_ = ctx; identify_.setWorkHook(h,ctx); }
  void setClock(uint32_t (*clock)(void*),void* ctx) { clock_=clock;clock_ctx_=ctx; }
  uint32_t outputNow() const { return clock_?clock_(clock_ctx_):last_tick_; }
  Qualification& qualification() { return qual_; }
  void qualificationHold(bool on) { qualification_hold_.store(on);act_.controlReservation(pairing_hold_.load()||render_hold_.load()||storage_hold_.load()||recovery_hold_.load()||qualification_hold_.load()); }


 private:
  friend class App;
  StartResult startEndpoint400Once(Dir d, uint32_t now, uint32_t epoch);
  bool persistedFilteredTravel(uint8_t) const { return false; } // unified direct-travel policy, independent of spd_max_us
  bool filteredTravelReady(Dir d, int on_us);
  StartResult startDirectOwned(uint8_t kind, Dir d, uint32_t now, uint32_t epoch, bool trial);
  enum Ctl : uint8_t { C_WAIT = 0, C_PULSE = 1, C_SETTLE = 2,
    };

  // 출력 경로
  bool gateAcquire();
  void gateRelease() { gate_.store(0, std::memory_order_release); }
  struct MoveDecision {
    bool applied=false;
    uint16_t mask=0;
    uint8_t code=kTdBadState,fresh=0;
    uint32_t at=0,epoch=0,observed_epoch=0;
    Fault fault=Fault::None;
    operator bool() const { return applied; }
  };
  MoveDecision writeMove(int us, uint32_t now, int8_t dir = 0, bool cached_close = false, uint32_t tune_ms = 0);
  uint32_t tuneWallLeft(uint32_t now, uint32_t cap) const;
  NativePlan tunePlan(uint32_t now, uint32_t wall, int us, int8_t dir, uint8_t* limit) const;
  bool tuneLeaseTick(uint32_t now,bool renew);
#if PC_CORE_MINIMAL
  struct EndpointDwell {
    uint32_t epoch=0, stamp=0, seq=0, last=0, since=0;
    uint16_t us=0;
    int8_t dir=0;
  } dwell_;
  void coreRetreatBegin(Dir hit,float ma,uint32_t now);
  void coreRetreatTick(uint32_t now);
  void coreRetreatFinish(uint8_t state,uint8_t why,uint32_t now);
  void coreRetreatAccount(uint32_t now);
#endif
  void noteOutputRetired(uint32_t now);
  void noteNeutralTail(uint32_t now);
  bool neutral_tail_=false;
  void tuneRetireOutput(uint32_t now);
  void writeSafe(int us);          // 중립/분리: 항상 쓴다
  void toNeutral();
  int pulseUs(Dir d) const;
  int pulseWidth(Dir d,uint16_t off) const;

  // 상태 전이
  void handleStop(StopReason why, uint32_t now,bool keep_neutral=false);
  void enterFault(Fault f, uint32_t now);
  // R22E: while a directional write is active, a proven output configuration failure (register readback) or no rising pad edge
  // for kOutObsPeriods configured PWM periods ends the operation with Fault::Output (never judged from a single sample).
  void outputSupervise(uint32_t now);
  void jogTrack(uint32_t now);
  void completeProgram(uint32_t now);
  StartResult beginProgram(const ProgramData& p, uint32_t now, uint32_t epoch, bool clock);   // R22J142: startProgram / alignProgram body
   // R22J142: the close probe after a (validated or misfit) open model
  void endPulse(uint32_t now, bool to_settle);
  void finishJog(uint32_t now);
  // R22J195: the Manual deadline, owner side. The independent cutoff does not need any of these to cut the output.
  void beginHold(uint32_t now);

  // tick 부분
  void drainCurrent(uint32_t now);
  bool ordinaryLive(uint32_t now,int8_t dir,uint16_t us) const;
  bool ordinaryCurrentContinuation(uint32_t now,int8_t dir,uint16_t us) const;
  void processCurrent(const CurrentSample& c, float decision_ma, uint32_t now);
  void updatePressureDerived(uint32_t now);
  void runTick(uint32_t now);
  bool programClock(uint32_t now);        // the Program reference / phase clock of runTick (false: its natural end ended this tick)
  bool pressureFaulted(uint32_t now);     // runTick's unusable-pressure fault rule (true: entered the fault)
  void runCalc(uint32_t now);             // Main116 v3 (P3): a Run's ordinary calculation while an endpoint escape owns the output
  enum SimpleStage : uint8_t { SimpleOff, SimpleInitial, SimplePlace, SimpleReference,
    SimpleSearchDrive, SimpleSearchObserve, SimpleFitDrive, SimpleFitObserve, SimpleAverage };
  struct SimpleWindow {
    double sum=0; float lo=INFINITY,hi=-INFINITY; uint32_t n=0,first=0,last=0;
    float mean() const{return n?(float)(sum/n):0;}
  };
  struct SimpleTune {
    SimpleStage stage=SimpleOff; SimpleWindow win[2];
    uint32_t since=0,duration=50,cycle=0,place_drive=0,first_drive=0,last_drive=0,stamp=0;
    float tol=0,place_guard=0,reference=0,noise=0,local_noise=0,debt=0;
    int8_t dir=0,place_dir=0;
    bool returning=false,drive_seen=false,pressure_bad=false,current_gap=false;
    uint8_t rep_n=0,fit_k=0;   // R18: finished repeated attempts (search excluded); direction being fitted
    bool rep_built=false,exhausted=false;   // exhausted: clean search reached the policy ceiling
    // R19: placement PI integral (mmH2O*s) over this placement's own fresh samples only; zero at every stage entry.
    float place_i=0;uint32_t place_t=0;bool place_have=false;
  } simple_;
  // R18: exactly kRepPerDir alternating attempts per direction at the one search duration. Native pressure
  // acquisition timestamps are kept raw per attempt (bounded, decimated to half a bin) and aligned to the
  // first native current sample attributable to that exact rectangle; each attempt's own quiet reference is
  // subtracted and only the usable attempts of one direction are averaged before that direction's fit.
  static const uint8_t kRepPerDir=3,kRepAttempts=2*kRepPerDir;
  static const uint32_t kRepBinMs=50,kRepPreMs=1000,kRepObserveMs=10000,kRepLateMs=1000;
  static const uint16_t kRepPreBins=(uint16_t)(kRepPreMs/kRepBinMs);
  static const uint16_t kRepBins=(uint16_t)(kRepPreBins+(kAlignLadderCeilingMs+kRepObserveMs)/kRepBinMs);
  static const uint16_t kRepRaw=640;   // >= (1300 ms reference + 3000 ms + 10000 ms) / (kRepBinMs/2)
  uint32_t rep_t0_=0;uint16_t rep_n_=0;bool rep_ovf_=false;
  uint16_t rep_dt_[kRepRaw];float rep_y_[kRepRaw];
  float rep_sum_[2][kRepBins];uint8_t rep_cnt_[2][kRepBins];
  float rep_noise_[2]={0,0};uint32_t rep_driven_[2]={0,0};
  void repClear(uint32_t now);
  void repRecord(uint32_t t,float mm);
  void repFinish(uint32_t now);
  void placeIntegrate(uint32_t t,float error);   // R19 Tune placement/return PI integral
  bool repTrace(int k,uint32_t now);
  bool repWindow(int k,uint32_t from,uint32_t to,float* mean) const;
  float repEvidence(int k);
  bool repConsistent(int k);
  void simpleStage(SimpleStage stage,uint32_t now,TunePhase phase,const char* message);
  void simplePressure(const PressureSample& p,uint32_t now);
  void simpleCurrent(const CurrentSample& c,uint32_t now);
  void simpleReview(uint32_t now,uint8_t code,const char* message);
  bool simpleLowConfidencePid(SpeedConfig* out);   // R21: bounded low-confidence PID, model-absent (pc_simple_tune.inc)
  void simpleBlocked(uint32_t now,Dir d);
  bool simpleOpenReady(uint32_t now) const;
  bool simpleMove(uint32_t now,Dir d,uint32_t ms,uint16_t off);
  void simpleTick(uint32_t now);
  void tuneTick(uint32_t now);
  bool tuneOpenReady(uint32_t now) const;
  // R322 (a/b/c): speed-mode identification without Tune-wide elapsed / attempt-count / cumulative-exposure endings.
            // progress invariant: is (d, ms at lvl) a NEW input?
  bool pg_have322_[2] = {false,false};
  bool pg_answered322_[2] = {false,false}; // only acquired directional pressure responses, never assumed shaft movement
   // R322 D6: the middle-of-span goal of the room legs (non-terminal), never below the measured need
  void meta322Fill(uint8_t code);                                 // TuneStatus::meta322 from what this run actually measured
  void seekWindowReset(uint32_t now);
  void tdAttemptEnd(uint8_t outcome, const LagFitDiag& f, uint32_t now);
  void finishTune(bool success, const char* message, uint32_t now, uint8_t code);
  StartResult startAutotuneImpl(float target, uint32_t now, uint32_t epoch, uint8_t* stage, const char** why);
  void jogTick(uint32_t now);
  void directTick(uint32_t now);                      // Main113
  void directAccount(uint32_t now);
  uint32_t directForwardCapMs() const;
  uint32_t directForwardWallMs() const;
  void directRecord(DirectOutcome o, uint32_t now);
  void directEnd(DirectOutcome o, uint32_t now);
  int directUs(Dir d) const;
  int directOnUs(uint8_t kind, Dir d) const;          // Main114: the width a direct operation of this kind publishes
  void goalTick(uint32_t now);
  void goalAccount(uint32_t now);
  void goalEnd(GoalOutcome o, uint32_t now);
  void calTick(uint32_t now);
  void calAddCurrent(const CurrentSample& c, CurrentQual q);
  void calFinish(bool ok, const char* msg, uint32_t now);
  MoveDecision applyPulse(Dir d, uint32_t ms, uint32_t now, bool cached_close = false);
  // R21A speed mode: fixed-cadence PWM-offset segments. The individual-drive clock (pulse_start_/pulse_len_ms_) starts at
  // the first non-neutral edge of a drive and is never reset by a same-direction command refresh.
  uint32_t restMs() const { return s_.spd_period_ms; }
  void speedTick(uint32_t now, bool pok);
  float speedStep(uint32_t now, bool admitted);
  bool speedCommand(float v, Dir* d, int* us) const;
  // R22 measured statistics (speed-mode run): every hi-stage level below is a multiple of the measured noise model.
            // transient quantification gate (LagIdentifier amplitude gate)
            // seek qualification aim = gate + (t + z_beta) x SE(settled difference)
            // measurement margin of a room/headroom decision (two decision units)
  uint32_t tuneMinMs() const;
  void tuneSwingSample(const PressureSample& p,uint32_t now);
  // R22 rate stage (speed mode, after both high-amplitude fits)
    // R22B: synthesis from the complete rows (also at a budget boundary)
  // R22H: the planned rectangle (rrow_) to the output gate. A plan whose pre-work readings are valid but older than their
  // freshness windows at the output clock (this tick's own estimator/planner work) waits DETACHED for newer readings and is
  // launched once at a later tick (ratePendTick), its wait charged to its horizon, headroom and budget; anything else keeps the
  // unchanged gate outcome.
   // 1 pressure / 2 current age beyond its window at t (all else admissible), 0 otherwise
  void rateEndPend(uint8_t res, uint32_t t);
  // R22C horizon support of the rate stage
   // planned largest contrast lag of a rectangle (samples)
  uint32_t rateAcqMs(uint16_t H) const;                          // lower bound of the quiet acquisition still needed for H (ms)
  // R22B: why a next rectangle cannot be driven now: 0 it fits, 1 measured room, 2 drive count/drive-time cap, 3 time budget
  // (R22C: 4 the planned rate resolution is out of reach at the protective drive cap)
                // R22B (R11): shortest analyzable rectangle of a direction
  uint32_t rateTailMs(int dir, float up) const;     // R22B (R11): post-drive wait + one settled pair after a drive of upper-bound response up
                 // R22B (R11): identification budget reached in the rate stage: finish from the complete rows
                   // R22B: sample position (at the measured cadence) of a time
  void tdRateCmd(uint8_t kind, int us, int8_t dir, uint32_t t);
  void tdRateId();                 // R22: diagnostic summary copy of rid_ (write-only evidence)

  // 판정 도우미
  StartResult stateGate(bool is_jog_or_cal);             // 상태/출력/버튼 선결 조건
  StartResult sensorGate(uint32_t now, bool need_pressure);
  bool pressureSensorOk(const PressureSample& p) const;
  bool zeroOk(const PressureSample& p) const;
  bool gaugeOf(const PressureSample& p, float* gauge_pa) const;
  bool pressureUsable(uint32_t now) const;               // 센서 유효 + 신선 + 영점
  bool currentHealthy(uint32_t now, Fault* why, bool for_start) const;
  bool motorCurrentReady(uint32_t now, Fault* why, bool for_start) const;

  uint32_t (*clock_)(void*)=nullptr;void* clock_ctx_=nullptr;
  Qualification qual_;
  uint32_t move_edge_=0,safe_edge_=0;
  std::atomic<uint32_t> xs_t_{0};
  std::atomic<bool> qualification_hold_{false};
  Actuator& act_;
  const bool out_en_;
  Settings s_;

  // 정지 경로 (교차 스레드)
  std::atomic<bool> stop_pending_;
  std::atomic<bool> maintenance_{false};
  std::atomic<bool> pairing_hold_{false};
  std::atomic<bool> render_hold_{false};
  std::atomic<bool> storage_hold_{false};
  std::atomic<bool> recovery_hold_{false};
  std::atomic<uint8_t> stop_reason_;
  std::atomic<uint8_t> gate_;
  std::atomic<int> servo_us_;
  std::atomic<int> neutral_a_;
  std::atomic<uint32_t> stop_requests_;
  std::atomic<uint32_t> stop_epoch_;
  uint32_t command_epoch_ = 0; // owner-lock protected; never refreshed by tick

  RunState state_;
  std::atomic<bool> output_active_{false};
  void setState(RunState s) {
    state_ = s;
    output_active_.store(s == RunState::Run || s == RunState::Jog || s == RunState::Cal, std::memory_order_release);
  }
  RunSource source_;
  Fault fault_;
  StopReason last_stop_;
  bool btn_down_, btn_prev_;
  uint32_t last_tick_;

  float manual_target_;
  float target_;
  // R22J195 Manual time limit (owner-lock protected)

  // 프로그램 (실행 시작 시 복사)
  PreparedProgram prog_;
  uint32_t prog_dur_ms_, prog_delay_ms_;
  uint32_t run_start_ms_;
  ProgPhase phase_;
  uint32_t elapsed_ms_;          // 프로그램 Running 경과(스냅샷용)
  uint8_t prog_life_ = 0;        // R22J142 kPl* while a Program run owns the output
  uint32_t prog_serial_ = 0;     // R22J142 lifecycle transition counter (input-once binding)
  float prog_p0_ = 0, prog_pend_ = 0;   // R22J142 evaluator at t = 0 / t = 1 (saturated to the target ceiling)

  // 펄스-정착
  Ctl ctl_;
  int8_t move_dir_;              // 현재 인가 중 방향 (0 = 없음)
  uint32_t pulse_start_, pulse_len_ms_, settle_end_;
  bool pulse_tripped_;
  int8_t last_pulse_dir_;        // 직전/현재 펄스 (늦게 도착한 샘플 귀속용)
  uint32_t last_pulse_start_, last_pulse_end_;
  bool last_pulse_active_;
  bool jog_pending_;
  Dir jog_dir_;
  uint32_t jog_ms_;
  bool hold_active_;
  uint32_t hold_since_;

  // R12 pressure-goal run (owner-lock protected, no allocation)
  GoalStatus goal_;
  bool goal_active_ = false, goal_q_active_ = false, goal_post_ = false;
  Dir goal_dir_ = Dir::Close;
  uint32_t goal_seq_ = 0, goal_gap_start_ = 0, goal_len_ms_ = 0, goal_wall_ms_ = 0, goal_ids_ = 0;

  // Main113 direct valve operation (owner-lock protected, no allocation)
  DirectStatus direct_;
#if defined(PC_FILTERED_ENDPOINT400_TRIAL) && PC_FILTERED_ENDPOINT400_TRIAL
  bool fe_once_consumed_ = false;  // only constructing a new Engine (boot) supplies a new slot
#endif
  FilteredEndpoint fe_;
  std::atomic<bool> fe_trial_{false}; // also read by lock-free STOP
  bool fe_discontinuity_ = false;
  bool filteredTravel() const { return direct_on_ && fe_trial_; }
  void filteredCurrent(const CurrentSample& c, CurrentQual q, float decision_ma, uint32_t now);
  bool direct_on_ = false, direct_release_ = false, direct_lost_ = false;
  Dir direct_dir_ = Dir::Close;
  uint32_t direct_hold_until_ = 0, direct_obs_t_ = 0, direct_lease_ = 0;
  // Main115 startup / end-stop state (pc_current.h): the policy, this operation's guard, the per-direction startup budgets (RAM; only
  // running evidence refills them) and the seq of the latest sample the guard tolerated (the final-output-clock current check honours it).
  StartPolicy sp_ = kStartPolicyUnqualified();
  MotionCurrentLpf direct_evidence_;  // starts at actual normal edge; idle cannot seed running evidence
  StartGuard sg_;
  uint16_t ride_left_[2] = {0, 0};
  uint8_t direct_prot_kind_ = 0;   // 1 start current, 2 hard current (the latest protective block of this operation)
  void directCurrent(Dir d, float ma, float decision_ma, const CurrentSample& c, uint32_t now, bool pulse_active);
  // Main116 endpoint backoff (owner-lock protected, no allocation): at most one, bound to the endpoint sample's operation / epoch / direction
  BackoffStatus bo_st_;
  bool bo_active_ = false, bo_pending_ = false;
#if PC_CORE_MINIMAL
  static const uint32_t kRetreatStageMs=100; // existing finite zero-staging allowance, not a current lease
  uint32_t bo_wall_=0, bo_serial_=0;
#endif
  Dir bo_hit_ = Dir::Close;
  uint8_t bo_ctx_ = kBcNone;
  uint32_t bo_ids_ = 0;
  // Main116 v4: kBbOwned = the backoff owns the output now (or waits for the paint in progress); kBbRefused = it was required but refused
  // (recorded; nothing directional written); kBbNone = none was attempted (one is already pending / active, or no output enabled)
  enum : uint8_t { kBbNone = 0, kBbOwned = 1, kBbRefused = 2 };
  uint8_t backoffBegin(Dir hit, uint8_t ctx, uint32_t now);
  bool backoffStart(uint32_t now);                          // the native write; false = refused (recorded), nothing directional written
  void backoffTick(uint32_t now);
  void backoffAbort(uint8_t why, uint32_t now);
  void backoffComplete(uint32_t now);
  void backoffClose(uint8_t state, uint8_t why, uint32_t now);
  void backoffAfter(uint32_t now);                          // the consumer's existing post-endpoint path
  int backoffUs(Dir rev) const;
  uint32_t backoffLimitMs(uint32_t now) const;
  void tripEnd(uint32_t now);                               // retire a general protection cut or finalize an earned reverse
  // Main115 MG90 follow-up: fixed-RAM trace of the consumed current samples around the latest direct operation (observation only)
  CurrentTrace ctrace_;
  void ctraceAdd(const CurrentSample& c, bool replay);

  // 센서 상태
  PressureSample p_;
  bool p_have_;
  uint32_t p_fail_;
  uint32_t p_last_seq_;
  bool p_bad_;
  uint32_t p_bad_since_;
  float gauge_mm_;
  bool gauge_ok_;                // 최신 샘플에서 게이지 계산 성공 (신선도 무관)

  CurrentSample cring_[32];
  uint8_t ch_, cn_;
  bool c_overflow_; // losing a not-yet-protected acquisition
  bool c_aw_trimmed_ = false; // protected rows trimmed before pressure/PID consumption
  MotionCurrentLpf motion_cur_;
  float cring_ma_[32]; // exact per-acquisition control magnitude; NAN when unqualified
  bool motion_cur_gap_ = false;
  uint32_t cur_dropped_;
  CurrentSample c_;
  bool c_have_;
  uint32_t c_protected_seq_=0;
  bool c_protected_have_=false;
  uint32_t refused_blocked_;

  EndpointLatch ep_;

  // 보정
  CalStatus cal_;
  uint32_t cal_start_;
  uint32_t cal_last_seq_;
  bool cal_have_seq_;
  int cal_n_;
  double cal_sum_;
  float cal_first_, cal_min_, cal_max_;
  bool cal_done_pending_;
  CalResult cal_res_;
  uint32_t cal_serial_ = 0;

  uint32_t pid_seq_=0;
  SpeedPid spd_;                 // R21A speed-mode controller state
  uint32_t seg_start_=0;         // R21A: edge of the current command segment (NOT the drive clock). R22J171: the lease runs from it
  uint32_t spd_evid_t_=0;        // R22J171: acquisition time of the pressure sample of the latest speed decision that wrote output
  // R21A/R22 speed-mode Tune: probe amplitude, bound context and the high-amplitude models.
  uint16_t tune_off_us_=0,tune_hi_us_=0;
  ProbeModel hi_close_model_;     // control-side model (the diagnostic copy is never read back)
  // R22 measured noise model and rate stage state (owner-lock protected, fixed size, no allocation)
  NoiseModel nm_;
  StatWin nm_win_;
  uint32_t nm_from_=0;
  uint8_t nm_refs_=0;
  RateIdentDiag rid_;
  RateRow rrow_;
  bool rate_row_open_=false,rate_room_=false,rate_level_ok_=false,td_rate_=false;
  int8_t rate_last_dir_=-1;
  uint8_t rate_dir_=0,rate_rows_=0,rate_room_n_=0;
  float rate_room_lvl_=0;
  // R22C: quiet acquisition for the planned horizon (no drive meanwhile), the row it was started for, the planned horizon
  // of the open rectangle, and the measured post-drive settle delay beyond the plan per direction (samples)
  // R22F: every fresh valid sample that arrives during RateSettle, in order (onPressure appends, the control tick consumes all):
  // a control tick that runs late (e.g. a long support evaluation) no longer skips a sample of the contiguous acquisition
  static const uint8_t kRsQ=20;   // >= one App drain (16 ring samples + the newest kept beyond a full ring)
  struct RsSample{uint32_t t;float y;uint32_t seq;};
  RsSample rsq_[kRsQ];uint8_t rsq_n_=0,rsq_ovf_=0;
  // R22F acquisition discriminators: segment restarts by a sample-time gap > 1.5 nominal periods, lost samples (the sequence numbers
  // missing between consecutive acquisition samples: hand-off losses, invalid readings, queue overflow),
  // the largest sample interval (ms), the longest segment (samples), the most samples consumed by one tick, the longest support
  // evaluation (us, the qualification clock; 0 where no clock is configured)
  bool rate_acq_=false,rate_acq_force_=false;uint8_t rate_acq_rst_=0;uint16_t rate_acq_h_=0,rate_acq_min_=0,rate_hplan_=0,rate_hx_[2]={0,0};
  // R22H: the waiting plan, bound to its run (tune start), input/stop epochs and the committed model it was planned with;
  struct RatePend { bool active=false,close=false,cached=false,endpoint=false; uint32_t t_plan=0,start=0,epoch=0,stop=0; uint16_t hl=0,sup=0; float hz=0; };
  RatePend rp_;
  // R22B: the latest accepted settled pair (pre-drive pair of the next rectangle / post-drive pair of the open one) and the
  // pre-drive pair the OPEN rectangle started from (its slope and slope SE stay with the row: no later overwrite).
  struct RatePair { uint32_t t0=0,tl=0; uint16_t n=0; float mean=0,slope=0,kap=1,var_mean=0,var_slope=0,cs=0; };   // cs: centroid s after t0
  RatePair rate_pair_,rrow_pre_;
  float rs_prev_c_=0;              // centroid (s after the pair start) of the previous settle window inside the pair
  float hi_amp_[2]={0,0},hi_tau_[2]={0,0},hi_dead_[2]={0,0};uint32_t hi_ms_[2]={0,0};
  // R22J: start classification, provisional controller, requested/effective target, best-effort Tune result
  uint8_t start_why_=0;
  float req_target_=0,eff_target_=0;bool warn_sat_=false;
  const SpeedConfig& spdCfg() const;
  bool hiModel(int d,float* rate,float* tau,float* dead) const;   // measured high-amplitude rate (mm/s at tune_hi_us_), lag, delay
  bool rateSynthLimited(SpeedConfig* c, uint16_t* q = nullptr, uint8_t* off = nullptr);   // R22J142: *q |= kTqOffsetAssumed / kTqDirUnmeasured of the tuple; R22J171: kTqOffsetReused, *off = OffsetSrc per direction
  // R22J171: the configured start offsets (Settings::spd.open_us / close_us with Settings::spd_off evidence) bound at the run start
  uint16_t tune_cfg_off_[2] = {0, 0}; uint8_t tune_cfg_src_ = 0;
  bool cfgOffset(int dir, float umin, bool hm, uint16_t* u) const;
  bool tuneBestEffort(uint8_t code,const char* msg,uint32_t now);
  TuneStatus tune_;
  bool tune_active_=false;
  bool tune_skip_best_=false;   // R21: the next finishTune(false) must not convert to a best-effort candidate
  std::atomic<bool> tune_output_mode_{false}; // STOP is a different task
  bool tune_leased_=false;
  enum TunePressureEdge : uint8_t { kPeLevel=1, kPeTarget=2, kPeFloor=4 };
  uint8_t tune_pressure_cut_=0;
  TunePhase tune_pressure_phase_=TunePhase::Ready;
  uint32_t tune_pressure_epoch_=0,tune_pressure_edge_=0,tune_pressure_seq_=0,tune_pressure_stamp_=0;
  void tunePressureSample(const PressureSample& p,uint32_t now);
  uint8_t tunePressureCut() const;
  uint8_t takeTunePressureCut();
  uint8_t tune_lease_limit_=0;
  uint32_t tune_lease_end_=0,tune_wall_end_=0,tune_c_t_=0,tune_p_t_=0,tune_c_seq_=0,tune_p_seq_=0;
  LagIdentifier identify_;
  ProbeModel first_model_;
  uint32_t tune_start_=0,tune_phase_start_=0,tune_seq_=0;
  int tune_n_=0;double tune_sum_=0;
  float tune_min_=0,tune_max_=0,open_baseline_=0;
  bool seek_goal_cut_=false;
  bool swing_conflict_[2]={false,false};
  struct ColdWitness {bool tried=false;uint16_t width=0;uint32_t ms=0,request=0;float level=0,band=0,peak=0;};
  ColdWitness cold_[2];
  bool swing_cold_=false,swing_valid_=false;
  uint32_t swing_edge_=0,swing_seq_=0,swing_stamp_=0;
  int8_t swing_dir_=-1;
  float swing_from_=0,swing_peak_=0;
  uint32_t tune_pulse_ms_=0,tune_close_ms_=0;
  // R17: always-on planning history, NOT a fit/diagnostic or a position estimate.
  // A pending restore becomes eligible only after its real rectangle and settled completion.
  struct CloseHint {
    bool pending=false,valid=false,atm=false,zero=false,reversal=false;
    uint32_t run=0,epoch=0,start=0,end=0,settled=0,delivered=0;
    float before=0,after=0,noise=0,offset=0,rise_before=0,rise_after=0;
  } close_hint_;
  bool seek_open_settled_=false;
  // Current experiment identity is mandatory; historical dosing evidence is not.
  bool tune_atm_=false,tune_zero_=false;
  float tune_offset_=0;
  bool tuneContext() const;
  // R8 bounded exploration (never part of the identified model). All limits below are explicit and finite.
  // R13: every exploration drive, restore/room leg and identification probe is ONE continuous command that ends at the first fresh pressure
  // sample acquired after its command edge that reaches the drive's pressure level (response onset, qualifying response, room goal or the
  // target), or at its own planned exposure. The planned exposure is a protective bound chosen from the measured outcome of earlier drives;
  // it is not a presumed useful duration and none of these numbers is a measured rotation.
 public:
  static const uint32_t kSeekBurstCapMs=3000;       // protective REQUESTED-time ceiling only, not measured startup/speed/remaining stroke; PID Run keeps pulse_max_ms
  static const uint32_t kSeekDriveCapMs=24000;      // cumulative exploration drive per run, both directions (unchanged R8 value): ~2x the 12..14 s measured dead region, same order as the 27 s human-approved close exposure
  static const uint32_t kSeekWinMinN=10;            // distinct fresh samples per 1 s settle window (real cadence is about 19 Hz)
  static constexpr float kSeekMeanTolMm=0.5f;        // two consecutive 1 s window means must agree this closely (a drift of 1.5 mm in the 3 s rebaseline still passes its 2 mm p2p gate)
  static const uint32_t kSeekWinMaxGapMs=300;       // longest sample gap a settle window tolerates (= the pressure-freshness bound)
  static const uint32_t kSeekSettleMinMs=3000;      // neutral/detached, fresh settle before every evaluation
  static const uint32_t kSeekSettleCapMs=20000;     // no stable pressure by then -> fail closed
  static const uint32_t kSeekObserveMs=20000;       // neutral wait after the FIRST burst of a run before a plateau counts as "no response yet": 2x the 10 s transport delay the original plants carry
  static constexpr float kSeekOnsetMm=3.0f;          // a fresh sample (acquired after the drive's command edge) this far from the pre-drive reference means the drive's response has started
  static constexpr float kTuneOverMinMm=10.0f;       // R13: abort a run whose gauge exceeds the target by max(this, the qualifying response) or reaches the pressure limit; 10 = 1.25 x the 8 mm fit amplitude floor. R22B speed mode: the envelope is target + this (finite); a larger measured aim is refused before motion
  static const uint32_t kSeekNeutralMaxMs=60000;    // hard ceiling for one burst's neutral wait (observation + stabilisation)
  static const uint32_t kSessionCapMs=570000;       // 135 s + 300 s + 135 s absolute ceiling for the whole run
  // Main128 target alignment (Jun: when the current pressure differs from the requested Auto Tune target, first bring the actual pressure
  // to that target and let it settle, then begin identification). MCU-owned Align follows the motion-free Baseline gate. It reuses the Tune
  // exploration primitives: ONE finite burst per step (<= kSeekBurstCapMs, the protective Tune drive ceiling) ended by its planned length,
  // the first fresh sample at/over the target, a native trip, or (legacy non-core only) the kGoalAwayMm away rule; then the Tune settle windows (kSeekWinMinN fresh
  // samples per 1 s, gaps <= kSeekWinMaxGapMs, >= kSeekSettleMinMs neutral/detached, kSeekSettleCapMs cap).
  // Scope evidence bounds normal steps. Every rung of the optional cold Align ladder is positioning only, never a model or a bound.
  static constexpr float kAlignTolMm=5.0f;          // target band: half the 10 mm (1 cmH2O) step of the GUI target keypad
  static constexpr float kAlignDriftMm=1.0f;        // stable: the means of THREE consecutive covered 1 s windows (the kSeekSettleMinMs span) lie within this
                                                    // (a tenth of the keypad step; > 8 SE of a 1 s mean at the device's measured sd 0.52 mm / ~19 Hz;
                                                    // a drift above ~0.5 mm/s is not stable)
  // Stability fix (Main128 review F1/F2/F3): AT THE TARGET additionally needs every fresh sample of those three windows inside
  // target +- kAlignTolMm (sample extrema, not only means). A stable level whose samples are not all in the band is driven toward the
  // target when its mean is outside the band or its sample range <= kAlignTolMm (a quiet level at the band edge); a level that is not
  // stable (drift, oscillation, aliasing in-band means) is never accepted and never drives: it waits, and at kSeekSettleCapMs the
  // alignment ends Failed kAwUnstable (no identification, no candidate, nothing saved). There is no best-effort entry at the cap.
  static const uint8_t kAlignStepsMax=16;           // finite steps (each one burst decided from a settled level)
  static const uint32_t kAlignWallMs=2u*kGoalDriveCapMs+(kAlignStepsMax+1u)*kSeekSettleCapMs;   // 460 s wall: 2 x the Goal drive budget + one settle cap per evaluation
 private:
  uint32_t al_t0_=0;   // start of the current placement/positioning span (bounded by kAlignWallMs)
  AlignLadderDiag al_ladder_;
  void alignLadderEnd(uint8_t why,uint32_t refused=0){if(al_ladder_.end==kAlEndNone){al_ladder_.end=why;al_ladder_.refused_next=refused;}}
  bool alignLadderCarrier() const;
  uint8_t tune_attempt_=0;
  uint32_t seek_drive_ms_=0;
  uint16_t seek_n_=0;
  bool seek_ref_pending_=false,seek_go_=false,td_in_seek_=false;
  float seek_ref_=0,seek_resp_max_=0,seek_qual_resp_=0,seek_qual_gate_=0;
  int seek_wn_=0;double seek_wsum_=0;float seek_wmin_=0,seek_wmax_=0,seek_prev_mean_=0;bool seek_prev_ok_=false;uint32_t seek_wstart_=0;
  // R22 speed: control-side measured close-leg response (settled fall over its delivered exposure) used to size the
  // high-amplitude close probe, and the bounded close-probe retries sized from the measured close amplitude.
  float seek_cfall_=0;uint32_t seek_cms_=0,seek_comp_deliv_=0;uint8_t close_attempt_=0;
  bool seek_whave_=false,seek_wbad_=false;uint32_t seek_wlast_=0,seek_wgap_=0;
  bool seek_wclosed_=false,seek_wcov_=false,seek_onset_=false,seek_lat_known_=false;float seek_wmean_=0;uint32_t seek_onset_t_=0,seek_wait_ms_=0;
  // R11 restore legs: when responsive exploration has used up the room the next step needs, the opened responsive drive is closed back
  // in legs of at most kSeekBurstCapMs. Legs count against the same burst count, drive cap and phase deadline as every other burst.
  bool seek_comp_=false,seek_comp_go_=false,seek_comp_q_=false;
  float seek_comp_from_=0;
  uint32_t seek_net_ms_=0,seek_leg_ms_=0,seek_last_deliv_=0;
  // R13 drive planning from measured outcomes. seek_region_: an open drive has answered (the working region is reached; later drives restart
  // at the first exposure and may qualify). seek_room_: the current close leg makes room before the first open drive. seek_lvl_: pressure
  // level that ends the current drive (open >=, close <=). seek_slo_ms_ / seek_shi_ms_: longest unanswered / shortest answered exposure inside
  // the working region (they bracket the exposure that produces any response; neither is a measured motor start). seek_ans_ms_: last answered
  // open exposure (a restore leg never closes more than one such drive). seek_foot_: reference the working region answered from.
  bool seek_region_=false,seek_room_=false,seek_lvl_on_=false,seek_ev_=false;
  uint16_t seek_open_n_=0;
  float seek_lvl_=0,seek_foot_=0;
  uint32_t seek_close_ms_=0,seek_slo_ms_=0,seek_shi_ms_=0,seek_ans_ms_=0;
  // R22E working-region history: seek_best_resp_/seek_best_ms_: the largest answered (non-onset) open response since the last
  // reversal and its exposure; seek_qual_ms_ / seek_qual_from_: exposure and starting level of the qualifying drive; seek_loss_n_ /
  // seek_loss_lvl_: losses seen this run and the highest settled level at a loss; seek_reent_: the current close leg is a re-entry
  // leg ending at seek_reent_lvl_; seek_reclimb_: the next open drive is the first after a re-entry (marked in the trace).
  float seek_best_resp_=0,seek_qual_from_=0,seek_loss_lvl_=0,seek_reent_lvl_=0;
  uint32_t seek_best_ms_=0,seek_qual_ms_=0;
  uint8_t seek_loss_n_=0;
  // R322 input/pressure history (speed mode), NOT a shaft-position measurement.
  // Reversible answered cycles cannot clear the explored envelope just by returning
  // to an old pressure. Initial unmeasured travel tests the finite, geometrically
  // separated amplitude/exposure domain; it never blindly repeats a capped leg.
  // Exhausting that domain is limited observability, not shaft immobility, and
  // does not promise identification of arbitrarily long unobservable dead travel.
  uint32_t pg_ms_[2]={0,0};float pg_lo_[2]={0,0},pg_hi_[2]={0,0};
  uint16_t rate_retry_u322_[2]={0,0},rate_retry_ms322_[2]={0,0};
  uint16_t lr322_=0;            // LimitReason322 collected by this run
  bool open_end322_=false;      // no more open pulses this run (target / open endpoint / no new open input)
  bool room_given_up322_=false; // the room legs found no new close input: the middle-of-span goal is dropped (measured need kept)
  float rate_room_prev322_=0;   // distance of the level from the room goal before the latest room leg (progress, not a count)
  bool seek_reent_=false,seek_reclimb_=false;
  static const uint8_t kOutObsPeriods=4;           // R22E: >= 1 period for the LEDC duty update + 3 consecutive expected rising edges
  JogStatus jog_st_;
  OutputObs out_last_;
  bool out_have_=false;
  uint32_t out_drive_t0_=0;
  // R22E: a working-region loss (see seekLossTest) starts a pressure-observed close re-entry leg, or ends the run with an accurate
  // refusal (open-response plateau at the same level, or no answer to the reverse drive within the unchanged budgets).
  const char* refusal_;

  // R7 diagnostics: write-only from control logic, owner-lock protected (xs_* are the lock-free STOP mirror).
  TuneDiag td_;
  std::atomic<uint32_t> xs_n_{0};
  std::atomic<int> xs_us_{0};
  uint32_t xs_seen_ = 0;
  uint8_t td_next_[2] = {0, 0};
  void tdRequest(uint32_t now, float target, StartResult r, uint8_t stage, const char* why);
  void tdBegin(uint32_t now, float target);
  void tdCmd(uint8_t kind, int us, int8_t dir, uint32_t t);
  void tdRefuse(uint16_t mask, uint32_t at);
  uint16_t refuseMask(uint32_t now, uint32_t& observed_epoch, Fault& current_fault, bool check_magnitude = true) const;
  void tdReq(int idx, uint32_t now);
  void tdEnter(uint32_t now);
  void tdCurrent(float ma, bool in_win);
  void tdProbe(int obs, int slot, uint32_t now);
  void tdFinish(uint8_t code, const char* msg, bool ok, uint32_t now);
  void tdDrainStop();
  // R10 trace: written only by onPressure (distinct acquisitions) and tdBegin/tdCmd/tdFinish; no control path reads it.
  // R10B: points at owner-provided storage; null until attachTraceStorage, and every access below is null-safe.
  TuneTrace* tr_ = 0;
  void trSample(const PressureSample& p);
  void trDup();
  void trBegin(uint32_t run);
  void trOpen(int i, uint32_t t);
  void trEdge(int i);
  void trClose(uint8_t why);
  void trSeekCmd(uint8_t kind, uint32_t t);
  bool trActive() const;
  DebugHook hook_;
  void* hook_ctx_;
};

}  // namespace pc
