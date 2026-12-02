// pc_tune_trace.h -- acquisition-timestamped pressure trace around the autotune identification pulses (POD, fixed capacity, read-only evidence).
// Written only by Engine under the App state lock; never read back by control logic. Reset only by an accepted explicit startAutotune.
// Sample time `t_ms` is the PressureSample timestamp (sensor clock, same uint32 millisecond clock as Engine::tick(now)); `seq` is the
// PressureSample counter. Command edges `cs/ce/cd` are the Engine tick time of the SOFTWARE command handed to the Actuator (start, neutral,
// detach): they are not a measurement of PWM at the pin or of valve motion.
// R11 (protocol v2): a record has an origin. `ident` is an identification pulse (open = slot 0, close = slot 1); `seek` is the FIRST exploration
// burst of the run, held in slot 0 with its neutral tail until its settle window ends (why `seek_end`) or the run ends. A later identification
// open pulse takes slot 0 over (that is not counted as a replacement); a run that ends while exploring keeps the seek record.
// R13A: a seek in slot 0 may be a Close room leg; bind cs to the first same-run TdSeek and its Close flag16. Slot name is not direction.
#pragma once
#include <stdint.h>
#include "pc_rate.h"   // R22B: the run's variogram and contrast scratch live in this owner-provided block

namespace pc {

static const int kTrCap = 256;    // R17 bounded real rows/direction; overflow still marks incomplete, not universal 60 s coverage
static const int kTrPre = 24;     // newest distinct samples delivered before the pulse command (about 1.25 s at the 52 ms cadence)
static const int kTrPage = 16;    // rows per Console page

enum TrState : uint8_t { kTrNone = 0, kTrCollecting, kTrClosed };
enum TrWhy : uint8_t { kTrWhyNone = 0, kTrWhyNextPulse, kTrWhyRunEnd, kTrWhyStop, kTrWhyFault, kTrWhySeekEnd };
enum TrOrg : uint8_t { kTrOrgIdent = 0, kTrOrgSeek };
enum TrFlag : uint8_t {
  kTrValid = 1,      // pressureSensorOk(sample)
  kTrGauge = 2,      // a gauge value could be formed (mm is meaningful)
  kTrAtm = 4,        // sample carried an atmospheric reading
  kTrSameT = 8,      // t_ms equal to the previous distinct sample (repeated timestamp)
  kTrBackT = 16,     // t_ms earlier than the previous distinct sample
  kTrGap = 32,       // seq skipped values since the previous distinct sample (see miss)
  kTrSeqBack = 64,   // seq not ahead of the previous distinct sample
  kTrFirst = 128     // no earlier distinct sample known to the Engine
};
enum TrErr : uint8_t { kTrOk = 0, kTrUnavailable, kTrActive, kTrRange, kTrStaleRun };

struct TrRow {
  uint32_t t_ms = 0, seq = 0;
  float mm = 0;                     // gauge mmH2O (0 when !kTrGauge)
  int16_t lag_ms = 0;               // Engine last-tick clock at delivery minus t_ms (negative: stamped after the last tick), clamped to int16
  uint8_t flg = 0, miss = 0;        // miss: seq values skipped before this sample, saturating
};

enum TrDirFlag : uint8_t { kTrHaveCe = 1, kTrHaveCd = 2, kTrIsSeek = 4 };   // TrDir::fl (one byte, so the record layout and sizeof(TuneTrace) are unchanged)

struct TrDir {
  uint8_t st = kTrNone, why = kTrWhyNone, att = 0, repl = 0;
  uint8_t fl = 0;                    // TrDirFlag bits: neutral edge seen, detach edge seen, origin is the first exploration burst
  uint16_t n = 0, pre_n = 0, over = 0, dup = 0, stale = 0, inval = 0, miss = 0;
  uint32_t cs = 0, ce = 0, cd = 0, rev = 0;
  TrRow rows[kTrCap];
};

// R22: one speed-mode rate-stage rectangle (raw measured operands + software command edges; derived r, A, J are computed
// by the reader/serializer from these). Lives in the owner-provided block below, not in static DRAM. Never read by control.
static const int kTrRateCap = 16;  // = pc_rate.h kRateMaxRows
static const int kTrRatePage = 4;  // rows per Console page (R22B: wider rows, 4 per reply; pages rate0..rate3)
struct TdRateRow {
  uint32_t t = 0, start_t = 0, end_t = 0;      // plan tick; software move / neutral edges (tick ms)
  uint16_t u = 0, req_ms = 0, deliv_ms = 0, n_in = 0;   // PWM offset us, requested / delivered ms, in-drive samples
  int16_t start_us = 0;                        // written PWM of the move edge
  uint8_t dir = 0, cls = 0, flags = 0, detached = 0;    // 0 open 1 close; RateClass; RateRowFlag | 8 interrupted; detach seen
  float pre = 0, post = 0, se_lvl = 0;         // settled levels mm and the SE of one level
  float s_in = 0, s_pre = 0, se_r = 0;         // in-drive / pre-drive slope mm/s, SE of the rate
  float curv = 0, curv_se = 0;                 // in-drive quadratic term mm/s^2 (signed in the drive direction) and SE
  // R22B: pre-drive slope SE (of the settled pair BEFORE the drive), drift-adjusted settled response and SE, drift change
  // across the rectangle and SE, the decision quantile and local residual ratio used (pc_rate.h RateRow)
  float se_pre = 0, ad = 0, se_a = 0, dd = 0, se_d = 0, tq = 0, kap = 1;
  float kin = 1, kinq = 0;                     // R22B: in-drive residual ratio and its chi-square quantile (goodness of fit)
  // R22C: largest contrast lag (samples) and the variogram support at the close; Welch-Satterthwaite dof of the rate,
  // settled-response and drift-change contrasts (se_r/se_a/se_d/curv_se are decision-scale: SE x t(nu) / tq)
  uint16_t hor = 0, sup = 0;
  float nu_r = 0, nu_a = 0, nu_d = 0;
  uint16_t on_ms = 0, pad_ = 0;                // R22C: latest motion onset the data allow (ms after the delayed edge)
};
struct RatePage {
  uint8_t err = kTrOk;
  uint32_t run = 0;
  uint8_t n = 0, first = 0, cnt = 0;
  TdRateRow rows[kTrRatePage];
};

// Storage contract (R10B): the owner provides one constructed TuneTrace per Engine, outside the Engine, with a lifetime that covers the
// Engine's (the firmware allocates it once at boot, the host tests own it in the rig). Engine::attachTraceStorage binds it once and
// never releases or replaces it; `bound` makes a second Engine (or a second attach) refuse the same block. No code path allocates.
struct TuneTrace {
  uint32_t run = 0;
  TrRow ring[kTrPre];
  uint8_t ring_head = 0, ring_n = 0;
  bool prev_have = false;
  bool bound = false;                // set by the one Engine that owns this block (fits in the former padding: sizeof is unchanged)
  uint32_t prev_t = 0, prev_seq = 0;
  TrDir d[2];                        // 0 open, 1 close
  uint32_t rate_run = 0;             // R22: run id of the rate rows below
  uint8_t rate_n = 0;                // R22: rectangles recorded (rows hold min(rate_n, kTrRateCap))
  TdRateRow rate[kTrRateCap];        // R22: speed-mode rate-stage rectangles (owner-provided storage, not static DRAM)
  // R22B: the run's empirical variogram (pooled quiet segments) and the contrast scratch. Engine-private working storage of the
  // control task (never read by the Console directly: it gets a locked VgPage copy). Bounded, reset at every accepted start.
  Variogram vg;
  VgWork work;
  RateInBuf rin;                     // R22C: the open rectangle's in-drive samples (motion-onset profile at its close)
};
// R22B one locked copy of the variogram summary for the Console 'tunediag vg' reply.
// R22C: plus the long-horizon support (committed half-extent, model support, acquisition segment lengths) and one page of
// at most kVgLongPage model points beyond K ('tunediag vgl0..vgl2'; the 'vg' reply carries no points).
static const int kVgLongPage = 32;
struct VgPage {
  uint32_t run = 0; uint8_t K = 0; uint16_t segs = 0; uint32_t n = 0, d = 0;
  float step = 0, q = 0, sill = 0, infl_lr = 1, df = 0, tcrit = 0;
  bool vg = false;
  float g[kVgMaxLag + 1] = {0};
  uint16_t lsup = 0, sup = 0; uint8_t nl = 0, nseg = 0, first = 0, cnt = 0; float q2 = 0;   // g / gl: the drift-reduced model (raw-equivalent: + q2 h^2 / 2)
  uint16_t seg[kVgLongSegs] = {0};
  float hl[kVgLongPage] = {0}, gl[kVgLongPage] = {0};
};

struct TrSummary {
  uint8_t st = kTrNone, why = kTrWhyNone, att = 0, repl = 0, org = kTrOrgIdent;
  bool have_ce = false, have_cd = false;
  uint16_t n = 0, pre_n = 0, over = 0, dup = 0, stale = 0, inval = 0, miss = 0;
  uint32_t cs = 0, ce = 0, cd = 0, rev = 0;
};

struct TuneTraceInfo {
  uint32_t run = 0;
  bool active = false;
  TrSummary d[2];
};

struct TuneTracePage {
  uint8_t err = kTrOk;
  uint8_t dir = 0;
  uint32_t run = 0;
  uint16_t off = 0, cnt = 0;
  bool last = false;
  bool active = false;
  TrSummary sum;
  TrRow rows[kTrPage];
};

}  // namespace pc
