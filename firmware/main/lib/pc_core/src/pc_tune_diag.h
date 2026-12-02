// pc_tune_diag.h -- R7/R8 latched autotune diagnostic snapshot (POD, fixed capacity, read-only evidence).
// Written only by Engine under the App state lock (plus lock-free STOP counters mirrored by tick).
// Never read back by control logic. Reset only by an accepted explicit startAutotune.
// Times are Engine tick-clock ms (control tick quantization); `sw` events are software commands handed to the
// Actuator, NOT a measurement of PWM at the pin or of valve motion.
#pragma once
#include <stdint.h>
#include "pc_pid.h"
#include "pc_rate.h"
#include "pc_types.h"

namespace pc {

enum TdFail : uint8_t {
  kTdRunning = 0, kTdOk, kTdPressure, kTdFault, kTdTimeoutTotal, kTdTarget, kTdBaseline, kTdPulseTime, kTdDirection,
  kTdCloseRefused, kTdBidir, kTdPidRange, kTdTrip, kTdNoResponse, kTdBadState, kTdStop,
  // R8: seek drive/count/time budget spent, no pressure headroom for the next move, no settle after a burst; R22: rate stage
  // model refusal / row-time budget; R22B: the measured aim does not fit the finite operating envelope above the target
  // (refused before motion)
  kTdSeekExhausted, kTdHeadroom, kTdUnsettled, kTdFastResponse, kTdSpeedModel, kTdRateBudget, kTdEnvelope,
  // R22E: the open response ended twice at the same settled level below the target (measured plateau); a working-region loss whose
  // reverse (close) re-entry drives never answered within the unchanged exploration budgets
  kTdPlateau, kTdNoReverse,
  // R22J: the run ended with a LIMITED speed candidate (incomplete identification; never saved by itself: R22J171 an explicit Apply saves it)
  kTdLimited,
  // R322 (appended; existing numbers unchanged): the pressure limit (over_limit_) ending, protective -- formerly reported as the
  // non-protective kTdTarget; and the measured "no new safe useful action" ending of the progress invariant (no count/time cap)
  kTdPressureLimit, kTdNoNewInfo,
  // Main128 (appended; existing numbers unchanged): the target alignment before identification ended without reaching a settled level
  // inside the target band (TdAlign.why says how). Not a model-quality ending: no identification ran, so no candidate and no save.
  kTdAlign };
enum TdReq : uint8_t {   // where a start request was decided
  kTdReqNone = 0, kTdReqOk, kTdReqApp, kTdReqState, kTdReqOutput, kTdReqServoHold, kTdReqTarget, kTdReqSensor, kTdReqHeadroom, kTdReqEpoch, kTdReqPulse, kTdReqTrace };   // R10B: kTdReqTrace = no trace storage attached
enum TdEvKind : uint8_t { kEvNone = 0, kEvMove, kEvNeutral, kEvDetach, kEvStopNeutral, kEvMoveRefused };
enum TdRefuse : uint16_t {   // captured by the actual final output decision, not re-inferred by its caller
  kRfMaint = 1, kRfRender = 2, kRfStorage = 4, kRfRecovery = 8, kRfStop = 16, kRfEpoch = 32, kRfCurHealth = 64, kRfCurTrip = 128, kRfGate = 256, kRfPressure = 512, kRfQualification = 1024, kRfLimit = 2048, kRfDeadline = 4096, kRfGoal = 8192, kRfEndpoint = 16384, kRfContext = 32768 };

static const int kTdEvents = 16;
static const int kTdPhases = 8;     // Baseline, OpenPulse, OpenObserve, ClosePulse, CloseObserve, SeekSettle, SeekBurst, Rebaseline
static const int kTdProbes = 4;     // per observe phase: 15 s, 30 s, 45 s, final
static const int kTdAttempts = 3;   // open identification probe attempts (the first at the qualified length + at most two after a later search)
static const int kTdSeekRows = 64;  // exploration bursts (>= the 60-burst budget)

// Target placement record (Tune placement PI, pc_simple_tune.inc SimplePlace): what the MCU did to bring the actual pressure to the requested target before
// identification. Software command time, not shaft travel; levels are fresh gauge samples / 1 s window means (mmH2O).
#define PC_TUNE_ALIGN 1
enum TdAlignState : uint8_t { kAsNone = 0, kAsSettle, kAsDrive, kAsGap, kAsDone, kAsFailed };
enum TdAlignWhy : uint8_t { kAwNone = 0, kAwBlocked, kAwNoResponse, kAwAway, kAwBudget, kAwLegs, kAwWall, kAwSamples,
  kAwUnstable };   // stability fix (appended): no stable level within kSeekSettleCapMs of one settle evaluation
struct TdAlign {
  uint8_t state = kAsNone, why = kAwNone;
  int8_t dir = 0;                   // direction of the latest leg: +1 configured Open, -1 configured Close, 0 none
  uint8_t legs = 0, settles = 0;    // legs started (direction decisions from a settled level); settle evaluations entered
  bool unsettled = false;           // the deciding evaluation found no stable level by the settle cap (the alignment then ended kAwUnstable)
  uint16_t quanta = 0;              // finite outputs applied
  int16_t first_us = 0;             // written width of the first applied output
  uint32_t drive_ms = 0, t0 = 0, t_done = 0;
  float target = 0, tol = 0, start = 0, level = 0;   // level: the settled (or last covered) window mean of the latest evaluation
};

struct TdEvent { uint32_t t_ms = 0; int16_t us = 0; int8_t dir = 0; uint8_t kind = 0; };

struct TdPhase {                    // accumulates over every visit to the phase (R8: Baseline-like and probe phases can repeat)
  uint32_t t0 = 0, t1 = 0;          // last entry / last fresh sample (tick ms)
  uint16_t n = 0, cur_drive_n = 0, cur_idle_n = 0;
  uint8_t visits = 0;
  bool entered = false;
  float first = 0, last = 0, mn = 0, mx = 0;
  float ma_drive = 0, ma_idle = 0;  // signed current with largest magnitude in/out of the pulse window
};

struct TdPulse {
  int8_t dir = 0;                   // +1 open, -1 close, 0 never attempted
  bool started = false, ended = false, detached = false;
  uint16_t attempts = 0, refused = 0;
  uint16_t req_ms = 0;              // requested probe duration
  uint16_t delivered_ms = 0;        // tuneTick's own delivered = end - start
  uint32_t req_t = 0, start_t = 0, end_t = 0, detach_t = 0;
  int16_t start_us = 0, end_us = 0;
};

// R8: one exploration burst. Exploration only: it is never part of the identified model.
// R13: one continuous drive. req_ms is its planned exposure (a protective bound), deliv_ms the software command time it was actually applied.
struct TdSeek {
  uint32_t t_start = 0;             // tick ms the burst command was issued
  uint16_t req_ms = 0, deliv_ms = 0;   // planned / measured (end - start) drive length
  float before = 0, after = 0;      // settled pressure mean before / after (after is valid when flags & 1)
  uint16_t settle_ms = 0;           // burst end -> settled
  uint8_t kind = 0;                 // R22E (former padding, sizeof unchanged): 1 re-entry close leg after a working-region loss, 2 first open after it
  uint8_t flags = 0;                // 1 settled, 2 qualified (response >= qualifying amplitude), 4 reverse response, 8 burst refused/timing fault,
                                    // 16 close leg, 32 (R13) ended by its pressure level before the planned exposure, 64 (R13) room leg before the
                                    // first open drive, 128 (R13) first answer after unanswered drives (may contain dead travel: never qualifies)
};
// R8: one open identification probe attempt (the latest attempt is also what pulse[0]/fit[0] show).
struct TdAttempt {
  uint16_t req_ms = 0, deliv_ms = 0, n = 0;
  uint8_t outcome = 0;              // 0 running/none, 1 fit passed, 2 amplitude too small -> exploration, 3 other failure
  uint8_t stage = 0;                // LagFitDiag::stage at the last evaluation
  uint32_t t_pulse = 0, t_end = 0;
  float base = 0, noise = 0, end = 0, amp = 0, amp_gate = 0;
};

struct TdSet {                      // controls and calibration that autotune must not change
  uint16_t pulse_us = 0, neutral_us = 0, pulse_min_ms = 0, pulse_max_ms = 0;
  bool invert = false, cur_zero_acq = false, zero_valid = false, pid_valid = false;
  float trip_ma = 0, limit = 0, target_max = 0, zero_offset_pa = 0, cur_zero_mv = 0;
};

// R22 speed-mode Tune evidence (read-only, never read by control). Rate-stage rectangles are recorded here, NOT in
// pulse[]/ev[]/fit[]/trace, so every earlier tunediag/tunetrace section keeps its schema and meaning (those sections
// describe the high-amplitude identification probes exactly as before).
struct TdModel { float gain = 0, tau = 0, dead = 0; };   // high-amplitude fit: gain mm per delivered drive-ms, tau s, dead s
struct TdRateDir {                 // per-direction summary of the measured speed curve (control copy: Engine::rid_)
  uint16_t u_stall = 0, u_move = 0, u_next = 0;   // amplitude bracket and the next amplitude (us)
  uint8_t n = 0, done = 0, fail = 0;              // classified amplitudes, finished, RateFail
  float r_hi = 0, se_hi = 0, k = 0, se_k = 0, k_up = 0, u0 = 0, se_u0 = 0, u0_low = 0, start = 0;
  uint8_t budget = 0; float birge = 1;            // R22B: finished at the budget boundary; Birge ratio of the speed line
  float cz = 0, lof = 0, lofq = 0;                // R22C: pooled curvature z, speed-line chi2/dof and its upper quantile
};
struct TdRateIdent { TdRateDir d[2]; float theta = 0, tc = 0, gain = 0; uint8_t stage = 0; };
// R22H: the latest planned rate rectangle whose pre-work readings were older than their freshness windows at the output clock
// (this tick's own estimator/planner work) and that therefore waited detached for newer readings. res: 0 waiting, 1 launched,
// 2 horizon (the waited plan's horizon passed the committed model support), 3 headroom (the pre-drive level's drift bound over
// the wait), 4 budget, 5 refused at the gate for another reason, 6 target reached, 7 cancelled (STOP/epoch/run/model change),
// 8 the run ended while it waited (any refusal, fault, cancel or budget end: never launched afterwards).
struct TdRatePend {
  uint8_t n = 0, rep = 0, n_exp = 0, res = 0;   // deferred rows, repeated deferrals while waiting, plans that never launched, latest result
  uint8_t mask = 0;                 // first deferral: 1 pressure older than 300 ms, 2 current older than 100 ms at the output clock
  uint16_t work_ms = 0;             // output clock - the planning tick's clock at the first deferral (that tick's own work)
  uint16_t p_age = 0, c_age = 0;    // reading ages (ms) at that output clock
  uint16_t gap_ms = 0;              // planning tick -> drive edge of the launched row (the charged wait)
  uint16_t hl = 0, h = 0, sup = 0;  // run latency allowance (samples), charged horizon of the launched row, committed support
  uint32_t t_plan = 0, t_out = 0, t_launch = 0;
};

struct TdSpeed {
  uint8_t mode = 0;                 // 0 time-mode run, 1 speed-mode run
  uint8_t result = 0;               // 0 none/running, 1 candidate, 2 refused
  uint16_t u_hi = 0;                // high-amplitude probe PWM offset from neutral, us (command, not RPM)
  uint16_t period_ms = 0, max_us = 0, min_us = 0;   // speed settings bound at the run start
  uint32_t gen = 0;                 // settings generation at the run start
  TdModel m[2];                     // high-amplitude fits: [0] open, [1] close (lag/delay used by the synthesis)
  NoiseModel nm;                    // measured noise model of the latest quiet reference window
  uint8_t nm_refs = 0;              // reference windows evaluated (baseline + rebaselines + retries)
  float amp_gate = 0, aim = 0, onset = 0, detect = 0;   // derived hi-stage levels: transient gate, seek aim, onset, settled-difference detection (mm)
  float se1 = 0;                    // R22B: SE of a settled 1 s mean the levels derive from (variogram value at that horizon)
  uint8_t n_rows = 0;               // rate-stage rectangles; the rows live in the owner-provided TuneTrace block (tunediag rate0..2)
  TdRateIdent id;                   // per-direction amplitude bracket, rates, slopes, offsets, theta/tc, stage
  SpeedConfig cand;                 // synthesized speed candidate (valid only on success)
  TuneDetail fail;                  // R22B: typed refusal detail of the rate stage (as in TuneStatus::detail)
  // R22C: quiet acquisitions of the rate stage: count; the latest one's required horizon (samples), segment length (samples),
  // planned-contrast dof, start/end tick, result (0 running, 1 supported, 2 ended at the budget, 3 not quiet: refused) and
  // segment restarts (a settled-pair test failed inside it); model support (lags) and the drift-curvature shift q2 (mm^2/lag^2)
  uint8_t acq_n = 0, acq_res = 0, acq_rst = 0; uint16_t acq_h = 0, acq_len = 0, sup = 0; float acq_nu = 0, q2 = 0; uint32_t acq_t0 = 0, acq_t1 = 0;
  // R22F: the latest acquisition's sample-time gap restarts, lost samples, largest interval (ms), longest segment (samples), most
  // samples one tick consumed, longest support evaluation (us); acq_res 4 = sample_gaps, 5 = unsupported (see pc_console.cpp)
  uint8_t acq_gap = 0, acq_qmax = 0; uint16_t acq_drop = 0, acq_gmax = 0, acq_lmax = 0; uint32_t acq_wus = 0;
  TdRatePend rp;                    // R22H: planned rate rectangles that waited for newer readings (tunediag rp)
  // R22J171: configured start offsets bound at the run start (us; 0 where the evidence is none) and their evidence (OffsetSrc, offPack),
  // and the evidence of the candidate's start offsets (measured / configured = reused / none = assumed)
  uint16_t cfg_off[2] = {0, 0}; uint8_t cfg_src = 0, off_src = 0;
};

// R18 repeated minimum-pulse evidence, separate from the search minimum (minimum_ms/minimum_dir/minimum_symmetric).
// Attempt outcome: 0 not finished, 1 usable (averaged), 2 wrong sign (excluded), 3 invalid/missing observation (excluded).
// Direction provenance: 0 unobserved (no usable attempt), 1 measured (own averaged-trace model), 2 observed but not
// identified (averaged trace used only as conservative-P evidence). assumed[k]: a PID candidate uses the other direction's
// model for k (only without contrary evidence). An averaged fit needs >= 2 usable repeats. fit_stage: FitStage of that direction's averaged fit, 0xff not evaluated. result: 0 none, 1 limited PID from per-direction averaged models, 2 low-confidence PID (R21; was conservative P only, see TdLowConf).
#define PC_TD_REPEAT 1
#define PC_TD_REPEAT_GUARD 1   // >=2 usable repeats, contrary-evidence and spread guards, search-ceiling low-confidence result, fitted mask
static const uint8_t kTdRepAttempts = 6;
struct TdRepAttempt {
  int8_t dir = 0; uint8_t outcome = 0; uint16_t nominal_ms = 0, driven_ms = 0; int16_t edge_off_ms = 0;
  uint16_t pre_n = 0, post_n = 0, late_n = 0; uint32_t t_ref = 0, t_edge = 0;
  float ref = 0, noise = 0, resp = 0;
};
struct TdRepeat {
  uint16_t duration_ms = 0; int8_t search_dir = 0; uint8_t n = 0;
  uint8_t attempted[2] = {0, 0}, usable[2] = {0, 0}, wrong[2] = {0, 0}, invalid[2] = {0, 0};
  uint8_t prov[2] = {0, 0}, fit_stage[2] = {0, 0}; bool assumed[2] = {false, false};
  uint16_t bins[2] = {0, 0}; uint16_t driven_ms[2] = {0, 0};
  float noise[2] = {0, 0}, end[2] = {0, 0}, earlier[2] = {0, 0}, evidence[2] = {0, 0};
  uint8_t result = 0;
  // why (result 2): 1 no direction model / synthesis refused, 2 contrary wrong-sign evidence, 3 between-repeat
  // spread above its noise bound, 4 clean search reached the policy ceiling without a common duration.
  uint8_t why = 0; bool var_bad[2] = {false, false};
  float spread[2] = {0, 0}, spread_gate[2] = {0, 0};   // duration-normalised response spread and bound, mm at the mean driven span
  TdRepAttempt att[kTdRepAttempts];
};
// R21 low-confidence PID derivation (Engine::simpleLowConfidencePid). result: 0 not derived, 1 derived, 2 refused (no evidence).
// gain_src per direction (0 Open, 1 Close): 0 none, 1 averaged repeat response >= its detection gate (measured), 2 averaged
// repeat response below the gate (gate used as an upper response bound), 3 search rungs without a response (gate over the
// longest delivered rung: upper bound only), 4 wrong-sign repeats only (their magnitude or the gate, never a measured gain).
// k_dir: mm/(s*us) for that direction; k: the largest (conservative) used. resp/gate: mm; span_ms: drive span the response
// is divided by. timing_src: 1 fitted (unvalidated) lag/delay of a direction model, 2 assumed from the search's settled
// 1 s observation (tau = dead = 0.5 s), 3 assumed from the whole 2 s search observation (tau = dead = 1 s).
// ratio: evidence shrink in [0,1] (max repEvidence, 1 unknown); cap = Tune placement PI Kp / (1 + ratio), the Kp ceiling.
// A: common SIMC response time used; A_cap: the time at which Kp equals cap; capped: A_cap won. ti = Kp/Ki s, td = Kd/Kp s.
// None of these values is stored as a model: the proposal carries model-absent zeros (gain = tau = dead = 0, origin 0).
#define PC_TD_LOWCONF 1
struct TdLowConf {
  uint8_t result = 0; uint8_t gain_src[2] = {0, 0}; uint16_t span_ms[2] = {0, 0};
  float k_dir[2] = {0, 0}, resp[2] = {0, 0}, gate[2] = {0, 0};
  uint8_t timing_src = 0; bool capped = false;
  float k = 0, tau = 0, dead = 0, A = 0, A_cap = 0, ratio = 0, cap = 0, ti = 0, td = 0;
};

struct TuneDiag {
  // ---- last start request (updated by every request, accepted or refused)
  uint32_t rev = 0;                 // mutation counter: equal rev across sections = same snapshot
  uint32_t req_seq = 0, req_t = 0;
  float req_target = 0, req_gauge = 0;
  uint8_t req_stage = kTdReqNone, req_result = 0;
  const char* req_why = "";         // static literal, never null
  // ---- run (valid when run_id != 0)
  uint32_t run_id = 0;
  bool active = false, finalized = false, rec = false;
  uint32_t t_start = 0, t_fin = 0;
  float target = 0;
  uint16_t probe_req_ms = 0;        // first search burst length chosen at start (the qualified length is in the pulse rows)
  TdSet set0;
  uint8_t fail = kTdRunning, fin_phase = 0, fin_stop = 0, fin_fault = 0;
  const char* fin_msg = "";
  // R22J: the run's warnings (kTq*), quality-negative rate rows, limited result, the requested target, the converted ending
  // (the original code/message a quality or convenience end carried) and the synthesis stage that left the model incomplete
  uint16_t quality = 0; uint8_t q_neg = 0, q_synth = 0, warn_code = 0; bool limited = false; float requested = 0;
  const char* warn_msg = "";
  // baseline / admission / render wait
  uint16_t base_n = 0;
  float base_min = 0, base_max = 0, base_mean = 0, base_noise = 0;
  uint16_t minimum_ms = 0;
  int8_t minimum_dir = 0;
  bool minimum_symmetric = false, low_confidence = false;
  uint32_t base_eval_t = 0;
  bool base_ok = false;
  uint16_t rw_ticks = 0;            // ticks that waited on render_hold at an admission point
  uint32_t rw_t0 = 0, rw_t1 = 0;
  uint16_t adm_refused = 0;
  uint16_t adm_mask = 0;
  uint32_t adm_t = 0;
  // software command evidence
  TdPulse pulse[2];                 // [0] open probe, [1] close probe
  int8_t cur_pulse = -1;
  TdEvent ev[kTdEvents];
  uint8_t ev_n = 0;
  uint16_t ev_dropped = 0;
  uint16_t n_move = 0, n_safe = 0, n_stop_neutral = 0;
  uint32_t stop_seen_t = 0;
  // per-phase pressure/current
  TdPhase ph[kTdPhases];
  uint32_t p_fresh = 0;
  // current / trip attribution
  uint32_t cur_n = 0, cur_invalid_n = 0, cur_drive_n = 0;
  float ma_max = 0;                 // signed current at largest magnitude, any sample during the run
  uint32_t ma_max_t = 0;
  bool ma_max_drive = false;
  uint8_t trip_kind = 0;            // 0 none, 1 driving-window trip
  uint8_t trip_phase = 0;
  int8_t trip_dir = 0;
  bool trip_pulse_active = false;
  float trip_ma = 0;
  uint32_t trip_t = 0;
  // identification operands: [0] open observe, [1] close observe; slots 0..2 checkpoints, 3 final
  LagFitDiag fit[2][kTdProbes];
  uint32_t fit_t[2][kTdProbes] = {{0}};
  uint8_t fit_have[2] = {0, 0};     // bitmask of filled slots
  // ---- R8 exploration / rebaseline (separate from the qualified identification above)
  uint8_t attempt_n = 0;            // open probe attempts started
  TdAttempt att[kTdAttempts];
  uint16_t sk_n = 0;                // bursts issued (sk[] holds min(sk_n, kTdSeekRows))
  uint16_t sk_unsettled = 0, sk_refused = 0;
  uint32_t sk_drive_ms = 0;         // sum of measured burst lengths (software command time, not shaft travel)
  uint32_t sk_t0 = 0, sk_t1 = 0;    // first entry / last settle completion
  uint8_t sk_enter = 0;             // times exploration was entered
  float sk_ref0 = 0, sk_last = 0, sk_resp_max = 0, sk_qual = 0, sk_qual_gate = 0;
  uint16_t sk_qual_ms = 0;          // length of the burst that qualified (0 = none)
  // R13: command edge -> acquisition stamp of the first fresh sample beyond the onset threshold, first and latest drive that showed one
  // (software command time plus plant and transport: NOT a measured motor start or shaft rotation); longest unanswered exposure in the
  // working region (lower bound of the exposure that produces a response).
  uint32_t sk_lat0 = 0, sk_lat = 0, sk_slo_ms = 0;
  uint8_t sk_loss_n = 0;            // R22E: working-region losses seen (re-entries started)
  float sk_loss_lvl = 0;            // R22E: highest settled level at a loss (mm)
  TdSeek sk[kTdSeekRows];
  uint16_t rb_n = 0;                // last rebaseline
  float rb_min = 0, rb_max = 0, rb_mean = 0, rb_noise = 0, rb_room = 0;
  uint32_t rb_t = 0;
  bool rb_ok = false;
  // post-run
  uint8_t apply = 0;                // 0 not attempted, 1 saved, 2 failed
  bool cancelled_after_review = false;
  uint32_t trips0[2] = {0, 0}, hi0 = 0;   // endpoint latch counters at run start
  // ---- derived on copy only (Engine::fillTuneDiag)
  uint32_t now_ms = 0;
  uint8_t live_phase = 0;
  TdSet set1;
  bool set_same = true;
  uint32_t d_trips_open = 0, d_trips_close = 0, d_idle_hi = 0;
  // ---- R21A speed-mode Tune (appended; see TdSpeed)
  TdSpeed spd;
  // ---- Main128 target alignment before identification (appended)
  TdAlign al;
  // ---- R18 repeated attempts and per-direction averaged traces (appended)
  TdRepeat rep;
  // ---- R21 low-confidence PID derivation (appended)
  TdLowConf low;
};

}  // namespace pc
