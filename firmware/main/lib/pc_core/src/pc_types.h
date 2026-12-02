// pc_types.h -- shared plain data types for the pressure controller (portable C++11, no Arduino).
// 단위: 압력 mmH2O(게이지), 전류 mA, 시간 ms(내부)/ds(프로그램, 0.1초).
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace pc {

// PCP v2: only control points are authoritative (no sampled playback array).
#define PC_PROGRAM_V2 1
// Core minimal ESP32-WROOM variant: program execution, recording, BLE and OTA routes
// are inactive; original source boundaries and on-device storage compatibility stay intact.
#ifndef PC_CORE_MINIMAL
#define PC_CORE_MINIMAL 1
#endif
// Restore only Connection in the minimal product. No other legacy feature is enabled.
#ifndef PC_CORE_CONNECTION
#define PC_CORE_CONNECTION 0
#endif
// R22J: Jun's direct command-execution policy (docs/FIRMWARE-RULES.md): an authorized Tune / control request is accepted and
// progressed best-effort inside the hardware limits; model quality is a warning, never a command veto; STOP / sensor / current /
// pressure / output protection is unchanged.
#define PC_R22J_POLICY 1
// R22J212: periodic current-threshold reversal, default off; current direct transitions follow PC_CURREV245 below.
#define PC_CURREV212 1
// R22J213: every reversal is bounded by its own device-owned expiry (Actuator::reverse*), independent of the control task.
#define PC_CURREV213 1
// Output safety: fired-arm recovery, neutral before retirement, bounded first neutral, per-sequence evidence, status text.
#define PC_CURREV216 1
// R22J245: the reversal is direct: drive -> reverse -> PID command with no scheduled neutral, and the PID state survives it
#define PC_CURREV245 1
static const int kMaxKnots = 24;      // 시간지표 프로파일 노트 수 상한 (360°..690°, 30° 단위 -> 13..24)
static const int kNameMax = 24;       // 파일 기본이름 길이(ASCII, 확장자 제외)
static const int kPathMax = 64;
static const int kHistory = 240;      // 그래프 이력(250 ms 간격 -> 60 s)
static const uint32_t kHistoryPeriodMs = 250;
static const float kPaPerMmH2O = 9.80665f;   // 1 mmH2O = 9.80665 Pa
// Unified target input and graph scale; not an output gate or measured-pressure limit.
static constexpr float kPressureCeilMmH2O = 20000.0f;
static constexpr float kPressureScaleMinMmH2O = 100.0f;
static constexpr float kPressureScaleFactoryMmH2O = 2500.0f;
static constexpr float kPreviousPressureCeilMmH2O = 10000.0f;
// The ceiling every PCSG settings / PCPG program reader before Main118 enforces (an old consumer rejects a record above it).
static const float kLegacyPressureCeilMmH2O = 5000.0f;
// Main121: endpoint escape (Main116 backoff) settings. esc_us = commanded PWM offset from neutral_us during the escape (not a measured
// servo speed or RPM); esc_ms = requested escape time (the earlier deadlines of the operation and the native deadline still cut it).
// The legacy values 1000 us / 500 ms reproduce the fixed Main116..119 escape (HAL end at neutral 1500, 0.5 s). They are the MIGRATION
// FALLBACK for a record without a valid escape sidecar and the factory value -- not a recommended or verified safe operating choice.
// Zero remains readable in legacy records. Core resolves it to the enabled factory duration at use.
static const uint16_t kEscUsMin = 20, kEscUsMax = 1000, kEscUsLegacy = 1000;
static const uint16_t kEscMsMin = 0, kEscMsEnabledMin = 20, kEscMsMax = 500, kEscMsLegacy = 500;
inline bool escMsValid(uint16_t ms) { return !ms || (ms >= kEscMsEnabledMin && ms <= kEscMsMax); }
// Main122 FACTORY escape values: the defaults of a new / unconfigured store and of 설정값 초기화 (explicit reset). They are NOT the
// non-core migration fallback. The core uses these defaults when there is no valid sidecar.
// Factory escape speed 800 us (Main122 owner decision from the actual 121 trials at 500 ms: 400..850 us completed the native escape with
// normal communication and a safe end; 900 us was followed by the first EIO / USB re-enumeration after Close, escape phase not observed,
// cause unknown -- NOT proven brownout; last stable 850, one 50 us step margin -> 800). 250 ms is the owner-selected factory time and has
// NOT been physically tested at the time of this source. Neither value is claimed physically safe.
// Legacy non-core Main124h factory escape TIME 20 ms (was 250).
// Release core factory is 50 ms; a stored valid nonzero duration still wins. It is the requested escape COMMAND duration only: the servo PWM is 50 Hz (20 ms
// period) and LEDC applies a new duty at the next period boundary, so 20 ms is about one PWM period of escape width -- no finer-than-20 ms
// mechanical action is implied, and the valve's actual motion in that time is unmeasured.
// Main124 (Jun, explicit correction: the earlier "600 mA" was a typo; 600 us is the actual setting): factory escape SPEED 600 us (was 800).
// New / reset stores only; saved sidecar values load as stored and the 1000 / 500 legacy fallback above is unchanged.
#define PC_ESC_FACTORY_DEFINED 1   // Main122: kEscUsFactory / kEscMsFactory exist (HOST tests select the 122 cases on it)
#define PC_FACTORY_124H 1          // Main124h: factory trip_ma 1100 mA, escape 20 ms (HOST tests select the 124h oracles on it)
#define PC_FACTORY_124 1           // Main124: factory triple trip_ma 1100 mA / escape 600 us / 20 ms
static const uint16_t kEscUsFactory = 600;
static const uint16_t kEscMsFactory = PC_CORE_MINIMAL ? 50 : 20;
inline uint16_t escMsEffective(uint16_t ms) { return PC_CORE_MINIMAL && (ms==0||!escMsValid(ms)) ? kEscMsFactory : ms; }
static_assert(kEscUsFactory >= kEscUsMin && kEscUsFactory <= kEscUsMax, "factory escape speed in range");
static_assert(kEscMsFactory >= kEscMsEnabledMin && kEscMsFactory <= kEscMsMax, "factory escape time in range");

// Main124h (Jun): factory endpoint trip current (Settings::trip_ma, the directional endpoint trip -- not a fault, not a hard limit).
// Same 50..5000 settings range. The separate anti-jam configuration remains unchanged.
static const float kTripMaFactory = PC_CORE_MINIMAL ? 600.0f : 1100.0f;

enum class RunState : uint8_t { Stopped = 0, Run = 1, Jog = 2, Fault = 3, Cal = 4 };
enum class RunSource : uint8_t { None = 0, Manual = 1, Program = 2 };
enum class ProgPhase : uint8_t { None = 0, Ready = 1, Delay = 2, Running = 3, Done = 4 };
enum class Fault : uint8_t {
  None = 0, PressureSensor = 1, PressureStale = 2, CurrentInvalid = 3, CurrentStale = 4,
  ActuatorLocked = 5, Internal = 6,
  Output = 7 };   // R22E: the servo PWM output path is proven misconfigured (register readback) or shows no pad edge while driven
enum class StopReason : uint8_t { User = 0, Remote = 1, Fault = 2, Complete = 3, Back = 4, Boot = 5, Console = 6, Calibration = 7, Button = 8, Goal = 9,
  Replaced = 10,     // R22J: the run ended because a newer accepted request replaced it (not a STOP: no request is revoked)
  Timed = 11 };      // R22J195: the GUI-set Manual time limit ended the run (device-owned, not a STOP request)
enum class CurrentQual : uint8_t { Nominal = 0, Zeroed = 1, Invalid = 2 };   // Nominal = 공칭값(미보정)
enum class Dir : int8_t { Close = -1, Open = 1 };
enum class StartResult : uint8_t {
  Ok = 0, AlreadyRunning, NotStopped, FaultLatched, NoPressure, NoZero, NoCurrent, OutputDisabled,
  NoProgram, TargetRange, Busy, BadState, Untuned,
  Pending,    // R22J: ACCEPTED and kept: it starts when its stated wait ends (reservation, sensor data, identification first, a
              // replaced run's stop); STOP revokes it. Not a completion and not a model-quality verdict.
  NoCutoff, // R22J195: timed Manual requires its independent cutoff
  FilteredTravelUnavailable }; // saved 400 full travel never falls back to legacy

// Main113: the explicit direct valve operation of the Manual screen (Engine::startDirect). Travel = one tap drives one direction until
// that direction's 1.5 A current endpoint (the existing EndpointLatch), STOP, a protection or its finite watchdog; Hold = drives only
// while the GUI keeps renewing a short touch lease. Only outcome Endpoint is an endpoint; every other ending leaves it unconfirmed.
// Commanded output and measured sensors only: never a shaft position, a percentage or a claim of mechanical closure.
enum DirectKind : uint8_t { kDkNone = 0, kDkTravel = 1, kDkHold = 2 };
enum class DirectOutcome : uint8_t {
  None = 0, Active, Endpoint,  // Qualified endpoint plus completed escape; a protective current latch alone is not evidence
  Released,                    // Hold: the touch ended (Up, slide-out, superseding touch) -- an operator end, not an endpoint
  TouchLost,                   // Hold: no fresh touch renewal within the MCU touch lease
  Watchdog,                    // Travel/Hold: the finite drive / wall watchdog ended it before any endpoint
  Stopped,                     // STOP, Back, an epoch change, a replacing request (stop = the reason)
  Fault,                       // a sensor/output fault ended it (fault = the fault)
  PressureLimit,               // Open: the fresh gauge reached the pressure limit
  PressureLost,                // Open: no fresh usable pressure (the limit cannot be checked)
  Refused,                     // accepted, but never admitted to a first edge (start refusal is a StartResult, not a record)
  OutputRefused,               // the native output owner refused the publication (no finite lease available)
  StartCurrent,                // Main115: an over-threshold current before running evidence (inrush, or a stall already at the start): a
                               // protective cut that blocks this direction like the endpoint latch -- NOT an endpoint, no closure credit
  HardCurrent,                 // Main115: a sample at/over the qualified hard ceiling (StartPolicy::hard_ma): an immediate protective cut
  EscapeFailed };              // Directional endpoint detected, but escape was refused/interrupted or not proved effective.
                               // No completed reference. Full Close may still have a logical closed result from the hit.
struct DirectStatus {
  bool fully_closed = false;  // Full Close filtered-current classification, not position/seal feedback
  uint32_t id = 0;                  // process-local counter, 0 = none since boot
  uint8_t kind = kDkNone;
  int8_t dir = 0;                   // +1 open, -1 close (logical, before the output-only invert mapping)
  DirectOutcome outcome = DirectOutcome::None;
  StopReason stop = StopReason::Boot;   // outcome Stopped only
  Fault fault = Fault::None;            // outcome Fault only
  uint32_t t_req = 0, t_first = 0, t_end = 0;   // request accepted / first directional native selection / end
  uint32_t drive_ms = 0;            // owner-observed time with a directional native selection, each slice bounded by its lease
  uint32_t cap_ms = 0, wall_ms = 0; // the watchdog bounds of this operation
  uint32_t renewals = 0;            // native publications (Travel and Hold) / accepted touch renewals (Hold: touch_renewals)
  uint32_t touch_renewals = 0;
  uint16_t on_us = 0;               // the directional width published (after the output-only invert mapping)
  float peak_ma = 0, end_ma = 0;    // largest |current| while active / the latching sample (Endpoint / StartCurrent / HardCurrent)
  bool ran = false;                 // Main115: running evidence observed (see pc_current.h StartGuard); false = no endpoint credit possible
  uint32_t over_ms = 0;             // Main115: over-threshold time this operation was tolerated (0 with the unqualified policy)
  bool filtered_trial = false;
  float decision_lpf_ma = 0.0f;      // last contributing ordinary acquisition, not the trace LPF
  uint32_t decision_lpf_seq = 0;
  uint32_t prot_before = 0;         // Main115: this direction's protective start-current count at the request
  bool p_start_valid = false, p_end_valid = false;
  float p_start = 0, p_end = 0;     // gauge mmH2O at the request / at the end (fresh samples only)
  bool latched = false;             // this direction's endpoint latch at the end
  uint32_t trips_before = 0, trips_after = 0;   // this direction's latch trip count at the request / at the end
};

// Main116 endpoint backoff (Jun: "끝점 도달 시 최대 속도로, 끝점 아닌 방향으로 0.5초 구동, 전류 무시, 그 뒤 끝점으로 설정."): the latest one.
// state: refused = the output never left the protected path (a protection or the native deadline was not available: nothing directional
// was written); interrupted = STOP / epoch / fault / revocation / pressure protection / an earlier deadline ended it before its time, no
// endpoint reference; completed = its time ran out (native alarm or owner clock), the output was stopped, THEN the hit direction's endpoint
// reference was committed. A logical backed-off reference, not a measured position or a closure.
// Main116 v3 (owner: "조그 놓아도 끝점으로 기록하기 전에 역방향 움직이는 건 당연한 거 아니야? 밸브는 절대 물리적 끝점에 머무르면 안 됨."): an
// earned escape is an autonomous phase: a held jog's release, lost touch or touch lease never interrupts it (why kBwRelease is no longer
// produced; the value stays for record compatibility). Main116 v4: nor does a GUI paint (kBwRender is no longer produced either: the escape
// waits for the paint in progress with no timeout) or an ordinary request (refused Busy).
enum BackoffState : uint8_t { kBoNone = 0, kBoPending, kBoActive, kBoCompleted, kBoInterrupted, kBoRefused };
enum BackoffCtx : uint8_t { kBcNone = 0, kBcDirect, kBcJog, kBcGoal, kBcRun, kBcTune };
enum BackoffWhy : uint8_t { kBwNone = 0, kBwStop, kBwFault, kBwRelease, kBwPressure, kBwDeadline, kBwNative, kBwState, kBwCurrent, kBwRender, kBwOff, kBwNoEffective };
struct BackoffStatus {
  uint32_t id = 0;                  // process-local counter, 0 = none since boot
  uint8_t ctx = kBcNone, state = kBoNone, why = kBwNone;
  int8_t hit = 0;                   // logical direction of the endpoint (+1 open, -1 close)
  uint16_t us = 0;                  // the HAL width written (Main121: neutral +- esc_us clamped to 500..2500; legacy 500 / 2500)
  uint32_t t_det = 0, t0 = 0, t_end = 0;   // endpoint sample consumed / first backoff write / end
  uint32_t ms = 0;                  // granted: min(esc_ms <= 500, every earlier deadline of the operation)
  uint32_t delivered_ms = 0;        // HAL write return -> end (native alarm interval when it ended natively)
  bool native_end = false;          // ended by the native alarm (no control tick needed)
#if PC_CORE_MINIMAL
  bool effective = false;           // witnessed same-phase effective LEDC pad rise BEFORE compare; not pulse completion
#endif
  uint16_t completed_pulse_us = 0;  // filtered shot only; native receipt, not a position measurement
  float peak_ma = 0;                // largest |current| consumed during it (observation only: it decides nothing)
  // Main116 v3 (P3) observation: a Manual / Program Run's ordinary speed-PID decisions taken while it was pending / driving (each a new
  // pressure sample; no ordinary output from any of them) and the PID's integral / filtered measurement rate (mmH2O/s) at its endpoint
  // sample and at its end. Not written by any other context (Tune, jog, Goal, direct operations).
  uint16_t calc = 0;
  float i0 = 0, i1 = 0, d0 = 0, d1 = 0;
};

// 현재 센서 상태: UI/콘솔/기록이 읽는 읽기 전용 스냅샷.
struct Snapshot {
  uint32_t now_ms = 0;
  RunState state = RunState::Stopped;
  RunSource source = RunSource::None;
  Fault fault = Fault::None;
  StopReason last_stop = StopReason::Boot;

  // 압력 (게이지, mmH2O). 유효하지 않으면 pressure_valid=false 이고 값은 의미 없음.
  bool pressure_valid = false;
  float pressure_mmh2o = 0.0f;
  float target_mmh2o = 0.0f;
  float pipe_abs_pa = 0.0f;
  uint32_t pressure_age_ms = 0xFFFFFFFFu;
  bool zero_valid = false;          // 게이지 기준(영점 또는 대기 센서) 확보 여부
  bool atm_sensor = false;          // 대기압 센서 사용 중

  // 전류 (GPIO35 ADC)
  CurrentQual cur_qual = CurrentQual::Nominal;
  bool cur_valid = false;
  float current_ma = 0.0f;          // 부호 있는 값(영점 기준)
  float cur_pin_mv = 0.0f;
  uint32_t cur_age_ms = 0xFFFFFFFFu;
  float trip_ma = 1500.0f;
  bool trip_open_blocked = false;   // 열림 끝점 트립 래치
  bool trip_close_blocked = false;
  uint32_t trips_open = 0, trips_close = 0;
  uint32_t prot_open = 0, prot_close = 0;   // Main115: protective start-current blocks (not endpoint trips)
  float peak_ma = 0.0f;             // 구동 중 최대 |I| (진단)

  // 구동기
  bool output_enabled = false;      // 빌드/보드 프로파일이 구동 출력을 허용하는가
  bool servo_attached = false;
  int16_t servo_us = 0;             // 현재 출력 펄스폭 (0=분리)
  int8_t move_dir = 0;              // -1 닫힘 / 0 정지 / +1 열림 (현재 인가 중)

  // R22J195 optional Manual time limit (GUI, RAM only, default off). The running deadline is fixed at the start.
  bool cutoff_ready = false;        // the independent cutoff passed its boot check
  // R22E: servo output evidence (OutputObs summary; register / on-chip pad-input evidence, never shaft or valve motion)
  bool out_obs = false;             // the HAL provides the observer
  bool out_cfg_ok = false;          // last register check passed
  bool out_armed = false;
  uint32_t out_rises = 0;           // rising edges since the last attach
  uint16_t out_w_us = 0, out_period_us = 0;   // latest measured high time / rise-to-rise period

  // 프로그램
  bool program_loaded = false;
  char program_name[kNameMax + 1] = {0};
  ProgPhase phase = ProgPhase::None;
  uint32_t elapsed_ds = 0, duration_ds = 0, delay_left_ds = 0;

  // 기록
  bool recording = false;
  uint32_t rec_elapsed_ds = 0, rec_max_ds = 0;

  // 주변
  bool sd_present = false;
  bool remote_paired = false;
  bool remote_armed = false;
  bool pairing_open = false;
  // R22J: request acceptance / progress, separate from model quality and tracking
  float target_requested = 0.0f, target_effective = 0.0f;   // the latest accepted run target as requested and as applied
  bool warn_saturated = false;      // that request (or its program points) was saturated to the configured target ceiling
  uint8_t pend_kind = 0;            // accepted request still waiting: 0 none, 1 manual, 2 program, 3 tune, 4 program alignment (R22J142 GUI open)
  uint8_t pend_why = 0;             // kPw* reason it waits
  uint8_t pend_last = 0;            // kPr* how the latest accepted pending request ended
  // R22J142 Program lifecycle (docs/R22J-COMMAND-EXECUTION.md 9): kPl* of the Program run owning the output (0 otherwise) and its transition
  // serial (every alignment / clock start / natural end / acknowledgement / stop increments it: a touch or a queued remote press bound to an
  // older value is never re-interpreted in the new state)
  uint8_t prog_life = 0;
  uint32_t prog_serial = 0;
  // R22J171: the selected mode's SAVED tuple: provenance (kMs*, kMsNone when untuned) and its kTq* quality (kTqLimited = a saved LIMITED model)
  uint8_t model_src = 0;
  uint16_t model_q = 0;
  DirectStatus valve;               // Main113: the current / last direct valve operation (appended)
  BackoffStatus backoff;            // Main116: the latest endpoint backoff (appended)
  uint32_t refs_open = 0, refs_close = 0;   // Main116: completed backoffs = committed endpoint references per direction
};
// R22J pending-request wait reasons and endings
enum PendWhy : uint8_t { kPwNone = 0, kPwReservation, kPwSensor, kPwIdentify, kPwRunEnding, kPwActuatorRest, kPwEndpoint, kPwProgram, kPwCurrent };
enum PendEnd : uint8_t { kPrNone = 0, kPrStarted, kPrStopped, kPrNoModel, kPrRefused, kPrReplaced };
enum TimedEnd : uint8_t { kTeNone = 0, kTeExpired = 1 };   // R22J195
// R22J142 Program lifecycle states (Snapshot::prog_life): aligning to / holding the program's t = 0 pressure after an explicit GUI open (clock 0);
// holding the terminal pressure after the natural end (clock frozen); t = 0 re-prepared by the acknowledgement (clock 0, ready for a separate Start)
enum ProgLife : uint8_t { kPlNone = 0, kPlAlign, kPlEndHold, kPlRearm };
// R22J tune quality bits (warnings carried with the result; none is a command veto)
enum TuneQuality : uint16_t { kTqRowNegative = 1, kTqLimited = 2, kTqBudget = 4, kTqNoModel = 8, kTqSaturated = 16, kTqStageEnded = 32,
  kTqResolution = 64, kTqEarly = 128,
  // R22J142 (one shared contract; R22J140 kept 256 inside pc_engine.cpp): a probe model that failed its fit-quality check is used UNVALIDATED
  // (256); the reference window was admitted unsettled with its measured drift in the decision unit (512); a start offset has no measurement
  // basis (neither a two-row line nor a measured stalled amplitude) and the LIMITED tuple uses 0 for it (1024); a direction's response was not
  // measured: it has no slope of its own, the LIMITED gain is the other direction's (2048). Each forces a LIMITED result (R22J171: saved only
  // by an explicit Apply, with these bits kept in Settings::spd_q / pid_q).
  kTqMisfit = 256, kTqUnsettled = 512, kTqOffsetAssumed = 1024, kTqDirUnmeasured = 2048,
  // R22J171: a LIMITED direction without a start offset measured by this run uses the configured (saved) start offset of the run's context
  // (Settings::spd_off evidence present, inside the output range, consistent with this run's measured amplitudes) instead of assuming 0.
  // Not a measurement and not a LIMITED cause by itself (the result is LIMITED for its other reasons).
  kTqOffsetReused = 4096 };
// R22J171: provenance of a saved controller tuple (Settings::pid_src / spd_src). kMsNone with a valid tuple = saved before provenance was
// recorded (PCSG v1..v3): origin unknown, shown neither as identified nor as user-configured. Source/quality combinations follow settingsRangeError; unknown and user-configured tuples carry no quality.
enum ModelSrc : uint8_t { kMsNone = 0, kMsIdentified = 1, kMsUser = 2, kMsRetained = 3, kMsInitial = 4, kMsPartial = 5 };
// R22J171: start-offset evidence per direction (Settings::spd_off, TuneStatus::off_src: 2 bits per direction, open bits 0..1, close 2..3):
// none (default / assumed 0), measured by the identification that produced the tuple, configured (entered by the user, a v1..v3 saved
// valid tuple, or a configured offset an identification reused).
enum OffsetSrc : uint8_t { kOsNone = 0, kOsMeasured = 1, kOsConfigured = 2 };
inline uint8_t offSrc(uint8_t packed, int dir) { return (uint8_t)((packed >> (2 * dir)) & 3u); }
inline uint8_t offPack(uint8_t open, uint8_t close) { return (uint8_t)((open & 3u) | ((close & 3u) << 2)); }

// R22E: the last one-shot raw valve drive (GUI valve page / Console jog). Commanded output and measured sensors only: neither a
// shaft position nor a claim that an opposite drive of equal length returns the pressure.
enum class JogOutcome : uint8_t { None = 0, Active, Done, Stopped, Fault, Refused };
struct JogStatus {
  uint32_t id = 0;                  // process-local counter, 0 = none since boot
  int8_t dir = 0;                   // +1 open, -1 close
  uint16_t req_ms = 0, granted_ms = 0;   // requested / after jog_max_ms and the hard pulse cap
  uint32_t delivered_ms = 0;        // software move edge -> neutral edge (0 while active)
  uint32_t t_start = 0, t_end = 0;
  bool p_start_valid = false, p_end_valid = false;
  float p_start = 0, p_end = 0;     // gauge mmH2O: last fresh sample before the move edge / latest fresh sample after it
  float peak_ma = 0;                // largest |current| while driving
  JogOutcome outcome = JogOutcome::None;
  bool out_obs = false, out_cfg_ok = false;   // output evidence of this drive (see OutputObs)
  uint32_t out_rises = 0;
  uint16_t out_w_us = 0;
};

// R12 pressure-goal approach: how the one MCU-owned goal run ended (or that it is still active).
enum class GoalOutcome : uint8_t {
  None = 0, Active, Reached, BudgetExhausted, WallTimeout, EndpointTrip, CurrentLimit, PressureInvalid, DirectionAway,
  OutputRefused, Stopped, Fault };
struct GoalStatus {
  uint32_t id = 0;                  // process-local run counter, 0 = none since boot
  bool active = false;
  int8_t dir = 0;                   // +1 open, -1 close
  float target = 0, start = 0, last = 0, best = 0;   // gauge mmH2O: goal, at start, last fresh sample, closest fresh sample
  uint32_t budget_ms = 0, drive_ms = 0, quanta = 0, samples = 0;   // commanded output time, not measured shaft travel
  uint32_t t0 = 0, t_end = 0;
  GoalOutcome outcome = GoalOutcome::None;
  StopReason stop = StopReason::Boot;   // meaningful only for outcome Stopped
  Fault fault = Fault::None;            // meaningful only for outcome Fault
};

struct PidConfig {
  bool valid = false;
  float kp = 0, ki = 0, kd = 0; // ms/mm, ms/(mm*s), ms*s/mm
  float gain = 0, tau_s = 0, dead_s = 0; // identified mm/ms, seconds
  uint32_t wait_ms = 0;
};
// R21A: control law selection. Time = legacy PID of commanded drive-ms at fixed pulse_us (unchanged).
// Speed = PID of a signed servo PWM offset (us from neutral) applied in fixed-cadence segments.
// R21A speed-command PID tuple. Command units are PWM microseconds from neutral_us, NOT a measured shaft RPM:
// a continuous-rotation servo has a near-neutral dead zone and a load/direction dependent speed curve.
// The controller output v is the command ABOVE the direction's start offset; the written offset is start + |v|.
struct SpeedConfig {
  bool valid = false;
  uint8_t model_origin = 0; // 0 absent/unspecified, 1 measured, 2 partial/unvalidated, 3 retained model
  uint8_t delay_origin = 0; // 1 fitted delay plus nominal command hold, extra delay unmeasured
  uint8_t law = 1; // unified effective-us law
  float kp = 0, ki = 0, kd = 0;          // us/mm, us/(mm*s), us*s/mm  (mm = mmH2O)
  float gain = 0, tau_s = 0, dead_s = 0; // R22: SIMC design slope mm/(s*us) above the start offset = max over directions of
                                         // max(measured point slope k, k_up / GM_tight); lag s; delay s (high-amplitude fits)
  uint16_t open_us = 0, close_us = 0;    // R22: start offset per direction, us from neutral = floor(max(dead-zone intercept u0,
                                         // its lower confidence bound u0_low raised by stalled amplitudes)), kept strictly below
                                         // the smallest amplitude measured as moving (pc_rate.h rateSynthesize)
};
// R8 appends SeekSettle/SeekBurst/Rebaseline after Cancelled so every R7 numeric value (0..8) is unchanged.
// R21A appended the speed-mode low-amplitude probes after Rebaseline so every earlier numeric value (0..11) is unchanged.
// R22 never enters 12..15 (the fixed half-amplitude/3x-duration low stage is replaced) but keeps their numeric values;
// the measured rate stage appends RateSettle/RatePulse.
// Main128 appends Align (18): before identification the actual pressure is brought to the requested target and settles there
// (Tune placement PI, pc_simple_tune.inc SimplePlace); every earlier numeric value (0..17) is unchanged. tunePhaseRunning covers it (>= SeekSettle).
enum class TunePhase : uint8_t { Ready=0, Baseline, OpenPulse, OpenObserve, ClosePulse, CloseObserve, Review, Failed, Cancelled, SeekSettle, SeekBurst, Rebaseline,
  OpenPulseLo, OpenObserveLo, ClosePulseLo, CloseObserveLo, RateSettle, RatePulse, Align };
inline bool tunePhaseRunning(TunePhase p){return (p>=TunePhase::Baseline&&p<=TunePhase::CloseObserve)||p>=TunePhase::SeekSettle;}
// R22B: the measured refusal detail travels BY VALUE with the status (no pointer into mutable Engine storage). `message` is
// always a static literal; callers (GUI, Console) format the numbers on their own task from their own locked copy.
struct TuneDetail {
  uint8_t why = 0;        // 0 none, else pc_rate.h RateFail of the speed-mode rate stage
  uint8_t dir = 0;        // 0 open, 1 close
  uint8_t stat = 0;       // R22C: the statistic a +- b that decided (TuneDetailStat; sizeof unchanged: former padding)
  uint16_t u = 0, u2 = 0; // PWM offsets us (amplitude; bracket upper end for too-few)
  float a = 0, b = 0;     // measured value and its SE, or need / room (mm)
};
// R22J212 (legacy PCSG v5 tail): periodic current-threshold reversal, default off.
// Legacy decoding supplies defaults; explicit Save uses the current encoder. Form defaults are not measured gear-release values.
// Reverse strength uses the existing effective maximum offset (spd_max_us within pulse_us); ranges: settingsRangeError.
static const float kJamNoiseMultMin=.25f,kJamNoiseMultMax=4.0f;
static const uint16_t kJamObservationMinMs=100,kJamObservationMaxMs=1500; // native50ms, quiet2H within64 samples
struct JamConfig {
  bool enabled = false;
  uint16_t detect_ma = 500;   // a judged sample with |current| at or above this triggers; below the separate hard trip_ma or it never acts
  uint16_t rev_ms = 100;       // delivered opposite output time of one reversal, ms
  uint16_t period_ms = 1000;   // current check period, ms
  float noise_mult = 1.0f;    // automatic empirical-noise envelope multiplier, not an absolute pressure threshold
  uint16_t observation_ms = 1000; // independent minimum native pressure-history duration
};
inline bool jamPressureIsDefault(const JamConfig& j) {return j.noise_mult==1.0f&&j.observation_ms==1000;}
inline bool jamIsDefault(const JamConfig& j) {
  const JamConfig d;
  return j.enabled == d.enabled && j.detect_ma == d.detect_ma && j.rev_ms == d.rev_ms && j.period_ms == d.period_ms && jamPressureIsDefault(j);
}
// ---- R322 interface I0 (integrator contract; append-only numbering, never renumber) -------------------------------
// Model metadata for the OPTIONAL sidecar beside the unchanged PCSG v7 core record. TuneStatus::meta322 is filled by the
// engine at a Tune end (natural or user-stopped partial); the store persists it bound to a model-tuple identity.
enum MeasBit322 : uint16_t { kMbOpenGain = 1, kMbOpenTau = 2, kMbOpenDead = 4, kMbCloseGain = 8, kMbCloseTau = 16,
  kMbCloseDead = 32, kMbOpenOffset = 64, kMbCloseOffset = 128, kMbNoise = 256, kMbRateOpen = 512, kMbRateClose = 1024 };
enum ManualBit322 : uint8_t { kMuGain = 1, kMuTau = 2, kMuDead = 4, kMuOffset = 8, kMuPid = 16, kMuRate = 32 };
// Why a model is LIMITED / why a Tune ended, for the UI cause display (bits; several may be set).
enum LimitReason322 : uint16_t { kLrOpenUnmeasured = 1, kLrCloseUnmeasured = 2, kLrMisfit = 4, kLrUnsettled = 8,
  kLrBelowNoise = 16, kLrNoNewInfo = 32, kLrDirectionBlocked = 64, kLrPressureLimit = 128, kLrUserStop = 256,
  kLrSensor = 512, kLrOffsetReused = 1024, kLrTargetReached = 2048, kLrCurrentLimit = 4096 };
struct ModelMeta322 {
  uint8_t end = 0;        // TdFail of the producing Tune; 0 (kTdRunning) = UNKNOWN / not recorded
  uint16_t meas = 0;      // MeasBit322 actually measured by that run (never inferred from legacy kTq* bits)
  uint16_t quality = 0;   // kTq* copy of that run (display only)
  uint16_t reasons = 0;   // LimitReason322
  uint8_t manual = 0;     // ManualBit322 user-edited since that run
};
// Saved-sidecar read status for one mode's tuple.
enum class MetaStatus322 : uint8_t { Unknown = 0, Valid, Absent, Torn, TupleMismatch, VersionUnknown };

struct TuneStatus {
  TunePhase phase = TunePhase::Ready;
  const char* message = "준비: 길게 눌러 시작";   // static literal only (R22B)
  TuneDetail detail;
  float target = 0, baseline = 0;
  uint16_t minimum_ms = 0; // first 10x search hit, or zero if unmeasured
  int8_t minimum_dir = 0;
  bool minimum_symmetric = false;
  // R21: the proposal is a bounded PID from weak/assumed evidence (no validated plant model); see Engine::simpleLowConfidencePid.
  // Replaces the R16..R20 numeric P-only fallback. RAM status only, never stored (the saved quality keeps kTqNoModel).
  bool low_confidence = false;
  // R18: directions whose own averaged repeat trace produced a model (bit0 Open, bit1 Close). Independent of
  // minimum_symmetric, which only describes the common search duration. RAM status only, never stored.
  uint8_t fitted_dirs = 0;
  // R21A: the mode, settings generation and speed context the run was started under; a Review candidate is
  // applicable only to the same mode/generation/context. spd_candidate is meaningful only for a speed-mode run.
  uint32_t generation = 0;
  // Immutable producer input epoch; result_epoch is its one known natural-end successor, never a consumer-time read.
  uint32_t origin_epoch = 0, result_epoch = 0;
  uint16_t period_ms = 0, max_us = 0;
  SpeedConfig spd_candidate;
  // R22J: warnings of this run (kTq*), quality-negative rate rows retained, and whether the candidate is LIMITED (incomplete
  // identification). requested = the target as requested (target = applied). R22J171: an explicit Apply saves a LIMITED candidate
  // durably with its quality; an identification-first request still uses it as a provisional (unsaved) controller.
  uint16_t quality = 0; uint8_t q_rows_negative = 0; bool limited = false; float requested = 0;
  uint8_t off_src = 0;
  uint8_t coeff_src = kMsIdentified;
  uint8_t persistence = 0; // 0 RAM, 1 pending, 2 verified durable, 3 storage error
  ModelMeta322 meta322;    // R322 I0: measured/end/reason metadata of this run (engine-owned; see ModelMeta322)
};
struct Settings {
  uint32_t generation = 0;
  PidConfig pid;
  // Preserve the PCSG field order. pressure_limit is archival for rollback;
  // target_max and display_max are the same runtime setting.
  float pressure_limit_mmh2o = kPressureScaleFactoryMmH2O;
  float target_max_mmh2o = kPressureScaleFactoryMmH2O;
  float display_max_mmh2o = kPressureScaleFactoryMmH2O;
  // Bounded servo contract. PID starts untuned; retained legacy gain is migration-only.
  float deadband_mmh2o = 0.0f;
  float ms_per_mmh2o = 1.0f;              // PCSG v1 reserved legacy field; never selected for control
  uint16_t pulse_us = 400;                // 중립에서의 편차(속도)
  uint16_t pulse_min_ms = 40, pulse_max_ms = 400;
  uint16_t settle_ms = 1500;              // 펄스 후 중립 대기
  uint16_t neutral_us = 1500;
  uint16_t jog_max_ms = 500;
  bool invert_dir = true;                 // false: 중립보다 긴 펄스 = 열림. Main116 factory default true (owner: "기본 설정값도 방향 반전 켜");
                                          // only for new / unconfigured storage and an explicit reset -- a valid saved value (false or true)
                                          // is decoded as stored by every PCSG version, never rewritten
  // 전류 (ACS712-05B 공칭: 185 mV/A, 중점 = 2500 mV @5V; ADC 핀 전압 -> 센서 전압 = pin_mv * divider)
  float cur_mid_mv = 2500.0f;
  float cur_mv_per_a = 185.0f;
  float cur_divider = 1.0f;               // 1.0 = 핀이 센서 출력과 같은 전압(클램프만)
  float trip_ma = kTripMaFactory;          // 방향성 끝점 트립 (오류 아님). new / unconfigured store and
                                          // 설정값 초기화 only -- every PCSG record stores trip_ma, so a saved value (e.g. 1500) loads unchanged
  bool cur_zero_acquired = false;
  float cur_zero_mv = 2500.0f;            // 영점 취득 평균 (센서 전압 기준)
  // 압력
  float zero_offset_pa = 0.0f;            // 영점 오프셋 (단일 센서)
  bool zero_valid = false;
  uint8_t pipe_addr = 0x76, atm_addr = 0;     // atm_addr 0 = 대기 센서 없음
  // 리모컨 / 기타
  bool remote_enabled = true;
  bool detach_after_stop = true;
  uint8_t brightness = 100;                  // 백라이트는 독립 하드웨어 -> 사용 안 함(예약)
  bool ack_current_nominal = false;          // 공칭 전류 환산 상태에서 구동 허용(콘솔/설정에서 명시 확인)
  uint8_t ctl_mode = 1;  // archival PCSG selector; no runtime reader
  SpeedConfig spd;                           // untuned until a speed-mode Tune is applied (or explicitly entered)
  uint16_t spd_period_ms = 100;              // decision cadence = command segment length, ms
  uint16_t spd_min_us = 1;                   // smallest command above the start offset that is issued; smaller = neutral
  uint16_t spd_max_us = 400;                 // largest written PWM offset, us (<= pulse_us)
  // R22J171 (PCSG v4 tail): provenance of each saved tuple (ModelSrc) and the kTq* quality of the identification that produced it,
  // and the start-offset evidence (OffsetSrc per direction, offPack). Derived by the App, never taken from a caller's settings draft.
  uint8_t pid_src = 0; uint16_t pid_q = 0;
  uint8_t spd_src = 0; uint16_t spd_q = 0;
  uint8_t spd_off = 0;
  JamConfig jam;  // archival PCSG fields; no output policy reader
  uint8_t min_drive_pct = 50; // fraction of direction maximum effective command, not neutral/bias
  uint8_t i_share_pct = 50;   // fraction of bounded normal PID request, before bias/duty/reverse
  float response_ratio = 1; // dimensionless; next explicit Tune only
  // Main121: NOT in the PCSG v7 record (byte-identical to 119); persisted only in the PCEX v1 sidecar bound to that record (pc_store)
  uint16_t esc_us = kEscUsFactory;  // endpoint retreat PWM offset from neutral, us
  uint16_t esc_ms = kEscMsFactory;  // endpoint retreat time, ms; core interprets a saved zero at use
};
// Historical mode=0 records can hold an independent, larger PWM setting.
// Keep both saved values, and never exceed either output limit at runtime.
inline uint16_t pressurePwmMax(const Settings& s) {
 return s.spd_max_us<s.pulse_us?s.spd_max_us:s.pulse_us;
}


struct ProgramMeta {
  char name[kNameMax + 1] = {0};
  uint32_t duration_ds = 600;       // 0.1초, 1 .. 6000
  uint32_t delay_ds = 0;            // 0.1초, 0 .. 600
  uint8_t source = 1;               // 0 녹화, 1 노트 프로파일, 2 파형
  // 노트 프로파일 (시계 위치는 순서 라벨)
  uint8_t knot_count = 0;           // 0이면 노트 없음(녹화 등)
  uint8_t start_hour = 12;          // 1..12
  int8_t dir = 1;                   // +1 시계 / -1 반시계
  uint16_t travel_deg = 360;        // 360..690, 30의 배수
  float smooth_pct = 0.0f;          // 0 선형 .. 100 PCHIP
  float knots[kMaxKnots] = {0}; // RAM-only clock-editor adapter; never serialized
  // 파형(원 명세 8장)
  float wave_lo = 0, wave_hi = 0;
  float wave_start_clock = 12.0f, wave_end_clock = 6.0f;   // 0..12 (12 == 0)
  int8_t wave_dir = 1;
  float wave_support = 0.0f;        // -0.5 .. +0.5
};

struct ProgramData {
  ProgramMeta meta;
  uint8_t count = 2;
  float time[kMaxKnots] = {0.0f, 1.0f}; // normalized time: exact endpoints 0,1
  float pressure[kMaxKnots] = {0};     // canonical control-point pressures
  bool valid = false;
};

struct ProgramEntry {
  char name[kNameMax + 1] = {0};    // 확장자 없음
  bool is_dir = false;
  uint32_t size = 0;
};

enum class CalKind : uint8_t { None = 0, PressureZero = 1, CurrentZero = 2 };
enum class CalPhase : uint8_t { Idle = 0, Running = 1, Done = 2, Failed = 3 };
struct CalStatus {
  CalKind kind = CalKind::None;
  CalPhase phase = CalPhase::Idle;
  uint8_t progress = 0, total = 0;   // n of total samples
  float result = 0.0f;               // 완료 값 (Pa 또는 mV)
  float spread = 0.0f;
  const char* msg = "";              // 정적 한국어 문구
};

enum class PairEvent : uint8_t { None = 0, Opened, SasReady, Done, Failed, Timeout, Unpaired, Rejected };
struct RemoteStatus {
  bool enabled = true;
  bool paired = false;
  bool window_open = false;
  uint32_t window_generation = 0;    // volatile consent identity; not STOP/inputEpoch or a persistent RF counter
  uint32_t window_left_s = 0;
  bool sas_ready = false;
  char sas[8] = {0};                 // 6자리 확인 문자열
  PairEvent last = PairEvent::None;
  bool armed = false;
  uint32_t presses_ok = 0, rejected = 0;
  uint32_t refusal_seq = 0;
  StartResult last_start_refusal = StartResult::Ok; // qualified fresh user intent only, never auth/replay traffic
  bool preparing = false;            // registration accepted: the cached remote images are being checked; no window yet
};

struct InfoStatus {
  const char* fw_version = "";
  const char* board = "";            // 보드 프로파일 라벨
  const char* panel = "";
  bool output_enabled = false;
  uint32_t uptime_s = 0;
  uint32_t free_heap = 0;
  bool settings_default_used = false;   // 저장된 설정이 손상되어 기본값
};

}  // namespace pc
