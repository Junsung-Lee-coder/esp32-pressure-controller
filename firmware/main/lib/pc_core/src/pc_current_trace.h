// Main115 MG90 follow-up: a fixed-RAM trace of the current samples around ONE Manual direct operation (travel / hold).
//
// pc::Engine owns one instance (no heap, no flash/NVS, no output, never touched from an ISR). Every row is a sample at protection's own
// consumption point (Engine::drainCurrent, under the App state lock), i.e. the existing native acquisition cadence (5 ms control task);
// it records what protection consumed and how protection classified it. Nothing here is an input to protection or to the output.
//
// Sections, oldest first:  pre  (up to kCtPre samples consumed just before the request; the operation's idle baseline)
//                          head (the first kCtHead samples from the request: request -> first applied edge -> startup)
//                          tail (the latest kCtTail samples of the drive; older ones are overwritten and counted in tail_dropped)
//                          post (up to kCtPost samples after the operation ended; the trace is closed when post is full)
// A new operation replaces the trace (prev_post_cut tells that the previous one had not completed its post section).
// The row width/direction is the native duty word's SELECTION read at acquisition (CurrentSample drive_us/drive_dir/drive_kind):
// it is not an LEDC register readback, a pad edge or a shaft motion. pin_mv is the producer's raw value in mV; ma is the existing
// conversion (pc_current.cpp currentMa) with the operation's conversion snapshot reported in the header. Nothing survives an MCU reset.
//
// Current LPF (Jun: "전류 센서에서 값이 튀었을 수도 있으니, 전류값에는 low pass 필터 쓰는 것도 고려해 봐."). The source had no current filter (one
// analogReadMilliVolts conversion per 5 ms; protection, the first-pulse guard and the endpoint / start guard read the raw sample). This adds
// ONE first-order low-pass of the current MAGNITUDE |I| (protection's own domain, so opposite polarities never cancel to a false zero):
//   y += (1 - exp(-dt / kCtLpfTauMs)) * (|I| - y),  dt = the acquisition spacing (0 counts as 1 ms)
//   seeded / re-seeded with the sample's own |I| (never 0, never a blend with older data) at the first usable sample, after an unusable
//   sample (invalid, rail, unusable settings), after an acquisition gap > kCtLpfGapMs and after any seq discontinuity (a lost sample);
//   an older / repeated seq and the ring-overflow replay never update it. Its value, acquisition time and seq move only with a contributing sample.
// The filter is OBSERVATION / noise-judgement only. Nothing in protection, the first-pulse guard, latches, outcomes or output reads it: the raw
// 1.5 A cut stays immediate, so the filter cannot prevent a raw trip. Its delay is measured in the HOST tests, not claimed zero.
// Idle spike log: usable samples protection evaluated outside a drive window (EndpointLatch::evalIdle, the high_detached counter) whose raw |I|
// reached trip_ma, grouped into events by the same rising-edge rule; the last kCtSpikeCap events, with the filter's behaviour during each.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "pc_hal.h"

namespace pc {

static const uint8_t kCtPre = 8, kCtHead = 48, kCtTail = 16, kCtPost = 8;
static const uint16_t kCtRows = kCtPre + kCtHead + kCtTail + kCtPost;   // 80 exposed rows
static const uint8_t kCtPageRows = 16;
static const uint8_t kCtPeriodMs = 5;   // the native control-task acquisition period this trace is sampled at (main.cpp controlTask)
static const uint8_t kCtLpfTauMs = 20;  // 4 native periods: a lone 5 ms sample moves y by 22.1 % of its excess; a sustained step 63 % in 20 ms
static const uint8_t kCtLpfGapMs = 20;  // a longer acquisition spacing re-seeds (no blending across lost samples)
static const uint8_t kCtSpikeCap = 8;

// verdict: protection's own classification of the row (0 when protection did not classify it)
enum : uint8_t { kCvNone = 0, kCvBelow = 1, kCvTolerated = 2, kCvEndpoint = 3, kCvStartCurrent = 4, kCvHardCurrent = 5, kCvInvalidFault = 6, kCvLate = 7 };
enum : uint8_t { kCpPre = 0, kCpHead = 1, kCpTail = 2, kCpPost = 3 };
enum : uint8_t { kCsIdle = 0, kCsRecording = 1, kCsPost = 2, kCsClosed = 3 };
// row flags
enum : uint8_t { kCfValid = 1, kCfUsable = 2, kCfProv1 = 4, kCfProv2 = 8, kCfKindShift = 4, kCfKindMask = 0x30, kCfReplay = 64, kCfNominal = 128 };
// row filter state: kClNone = this sample did not contribute (lpf NAN), kClSeeded = (re)seeded here, kClUpdated = an ordinary update
enum : uint8_t { kClNone = 0, kClSeeded = 1, kClUpdated = 2 };

struct CurrentTraceRow {
  uint32_t t_ms = 0;        // producer acquisition clock (CurrentSample t_ms)
  uint32_t seq = 0;         // producer sequence
  float pin_mv = 0.0f;      // raw producer value, mV
  float ma = NAN;           // converted signed mA; NAN when the sample is not usable (CurrentQual::Invalid)
  float lpf = NAN;          // filtered magnitude after this sample, mA (>= 0); NAN when this sample did not contribute
  uint16_t drive_us = 0;    // selected width of the native duty word at acquisition (0: none / not coherent)
  int8_t drive_dir = 0;     // logical direction of an ON selection (0 for an OFF selection)
  uint8_t flags = 0;        // kCf*
  uint8_t verdict = 0;      // kCv*
  uint8_t part = 0;         // kCp*
  uint8_t lpf_st = 0;       // kCl*
};

struct CurrentTraceInfo {
  uint32_t op = 0;          // DirectStatus id of the traced operation (0: none yet this boot)
  uint8_t kind = 0;         // DirectKind
  int8_t dir = 0;           // +1 open, -1 close
  uint16_t on_us = 0;       // the operation's commanded width
  uint32_t t_req = 0, t_first = 0, t_end = 0;   // owner clock; t_first 0 = no applied edge
  uint8_t outcome = 0, stop = 0, fault = 0;     // DirectOutcome, StopReason, Fault (as DirectStatus)
  float end_ma = 0.0f;
  float zero_mv = 0.0f, mv_per_a = 0.0f, divider = 0.0f; uint16_t trip_ma = 0; bool zeroed = false;   // conversion snapshot at the request
  uint8_t state = kCsIdle;
  uint8_t n_pre = 0, n_head = 0, n_tail = 0, n_post = 0;
  uint32_t seen = 0;          // samples consumed since the request (head + tail + tail_dropped + post)
  uint32_t valid = 0, invalid = 0;
  uint32_t tail_dropped = 0;  // drive samples overwritten in the tail ring (consumed and classified, not retained)
  uint32_t seq_gaps = 0;      // non-consecutive producer seq between retained-or-dropped consumed samples (a lost sample)
  uint32_t ring_drop = 0;     // producer samples the engine's 32-cell input ring lost while this trace recorded
  uint32_t replay = 0;        // worst-sample replays (the ring overflowed: its worst sample was consumed once more)
  bool post_done = false, prev_post_cut = false;
  uint32_t rev = 0;           // changes with every change of the exposed trace
  // LPF view of this operation (frozen with the trace; the live filter is in CurrentNoiseInfo)
  float lpf_at_req = NAN;     // filtered magnitude at the request (NAN: unseeded or older than kCtLpfGapMs)
  float lpf_peak = NAN;       // maximum filtered magnitude while recording (request -> end)
  float raw_peak = 0.0f;      // maximum raw |I| of the usable samples while recording
  uint8_t cut_verdict = 0;    // the first protective verdict (endpoint .. late) of a drive row, 0 none
  uint32_t cut_seq = 0, cut_t = 0;
  float cut_raw = NAN, cut_lpf = NAN;   // that row's raw signed mA and filtered magnitude
};

struct CurrentTracePage {
  bool ok = false;            // false: page out of range
  uint16_t page = 0, first = 0, n = 0;
  CurrentTraceInfo info;
  CurrentTraceRow rows[kCtPageRows];
};

struct CurrentLpfState {
  bool seeded = false;
  float y = NAN;              // filtered magnitude, mA
  uint32_t t_ms = 0, seq = 0; // acquisition time / seq of the last contributing sample
  uint32_t n = 0;             // contributing samples since the last (re)seed
  uint32_t reseeds = 0;       // re-seeds after the first seed (unusable sample, gap, seq discontinuity)
  uint32_t skips = 0;         // older / repeated seq ignored
};
struct CurrentSpike {
  uint32_t t_start = 0, seq_start = 0, t_last = 0;
  uint16_t n = 0;             // over-threshold idle samples in the event (saturating)
  uint16_t cross_n = 0;       // the event sample (1-based) at which the filtered magnitude first reached trip_ma; 0 = not reached
  float peak_abs = 0.0f, peak_pin = 0.0f, lpf_peak = NAN;
  bool replay = false;        // a ring-overflow replay contributed
};
struct CurrentNoiseInfo {
  uint32_t srev = 0;          // changes with every change of the spike log
  uint32_t read_ms = 0;       // owner clock of this copy (filter age = read_ms - lpf.t_ms)
  float trip_ma = 0.0f;
  CurrentLpfState lpf;
  uint32_t total = 0;         // events since boot
  uint8_t n = 0;              // events retained (<= kCtSpikeCap), oldest first
  bool open = false;          // the latest event is still over the threshold
  CurrentSpike ev[kCtSpikeCap];
};

class CurrentTrace {
 public:
  void begin(uint32_t op, uint8_t kind, int8_t dir, uint16_t on_us, uint32_t t_req, float zero_mv, float mv_per_a, float divider, uint16_t trip_ma, bool zeroed) {
    const bool cut = i_.state == kCsRecording || i_.state == kCsPost;
    const uint32_t rev = i_.rev;
    i_ = CurrentTraceInfo();
    i_.op = op; i_.kind = kind; i_.dir = dir; i_.on_us = on_us; i_.t_req = t_req;
    i_.zero_mv = zero_mv; i_.mv_per_a = mv_per_a; i_.divider = divider; i_.trip_ma = trip_ma; i_.zeroed = zeroed;
    i_.prev_post_cut = cut; i_.state = kCsRecording; i_.rev = rev + 1u;
    i_.lpf_at_req = lp_.seeded && !lpf_broken_ && (int32_t)(t_req - lp_.t_ms) <= (int32_t)kCtLpfGapMs ? lp_.y : NAN;
    for (uint8_t k = 0; k < rn_; ++k) { pre_[k] = ring_[(uint8_t)((rh_ + k) % kCtPre)]; pre_[k].part = kCpPre; }
    i_.n_pre = rn_; th_ = 0; last_ = nullptr; have_seq_ = false;
  }
  void firstEdge(uint32_t t) { if (i_.state == kCsRecording && !i_.t_first) { i_.t_first = t; ++i_.rev; } }
  void end(uint8_t outcome, uint8_t stop, uint8_t fault, float end_ma, uint32_t t_end) {
    if (i_.state != kCsRecording) return;
    i_.outcome = outcome; i_.stop = stop; i_.fault = fault; i_.end_ma = end_ma; i_.t_end = t_end; i_.state = kCsPost; ++i_.rev;
  }
  // one consumed sample; ma is the existing conversion (NAN when not usable)
  void add(const CurrentSample& c, bool usable, bool nominal, float ma, bool replay) {
    CurrentTraceRow r;
    r.t_ms = c.t_ms; r.seq = c.seq; r.pin_mv = c.pin_mv; r.ma = usable ? ma : NAN; r.drive_us = c.drive_us;
    r.drive_dir = c.drive_kind ? c.drive_dir : 0;
    r.flags = (uint8_t)((c.valid ? kCfValid : 0) | (usable ? kCfUsable : 0) | (c.provenance == 1 ? kCfProv1 : 0) | (c.provenance == 2 ? kCfProv2 : 0) |
                        (((c.drive_kind < 3 ? c.drive_kind : 3) << kCfKindShift) & kCfKindMask) | (replay ? kCfReplay : 0) | (nominal ? kCfNominal : 0));
    lpfUpdate(c, usable, ma, replay, &r);
    last_lpf_ = r.lpf; last_seq_add_ = c.seq; last_t_add_ = c.t_ms; last_replay_ = replay;
    // the rolling baseline that a later request copies as its pre section
    ring_last_ = &ring_[(uint8_t)((rh_ + rn_) % kCtPre)];
    if (rn_ < kCtPre) { *ring_last_ = r; ++rn_; } else { ring_[rh_] = r; ring_last_ = &ring_[rh_]; rh_ = (uint8_t)((rh_ + 1) % kCtPre); }
    last_ = nullptr;
    if (i_.state != kCsRecording && i_.state != kCsPost) return;
    ++i_.seen; if (c.valid) ++i_.valid; else ++i_.invalid;
    if (replay) ++i_.replay;
    else { if (have_seq_ && c.seq != last_seq_ + 1u) ++i_.seq_gaps; last_seq_ = c.seq; have_seq_ = true; }
    if (i_.state == kCsRecording) {
      if (usable) { const float a = ma < 0 ? -ma : ma; if (a > i_.raw_peak) i_.raw_peak = a; }
      if (r.lpf == r.lpf && !(r.lpf <= i_.lpf_peak)) i_.lpf_peak = r.lpf;
      if (i_.n_head < kCtHead) { r.part = kCpHead; head_[i_.n_head++] = r; last_ = &head_[i_.n_head - 1]; }
      else {
        r.part = kCpTail;
        if (i_.n_tail < kCtTail) { last_ = &tail_[(uint8_t)((th_ + i_.n_tail) % kCtTail)]; ++i_.n_tail; }
        else { last_ = &tail_[th_]; th_ = (uint8_t)((th_ + 1) % kCtTail); ++i_.tail_dropped; }
        *last_ = r;
      }
    } else {
      r.part = kCpPost; post_[i_.n_post++] = r; last_ = &post_[i_.n_post - 1];
      if (i_.n_post >= kCtPost) { i_.post_done = true; i_.state = kCsClosed; }
    }
    ++i_.rev;
  }
  // protection's classification of the sample just added (no effect when it was not retained in the trace)
  void verdict(uint8_t v) {
    if (ring_last_) ring_last_->verdict = v;
    if (last_) {
      last_->verdict = v; ++i_.rev;
      if (v >= kCvEndpoint && !i_.cut_verdict && (last_->part == kCpHead || last_->part == kCpTail)) {
        i_.cut_verdict = v; i_.cut_seq = last_->seq; i_.cut_t = last_->t_ms; i_.cut_raw = last_->ma; i_.cut_lpf = last_->lpf;
      }
    }
  }
  void ringDrop() { if (i_.state == kCsRecording || i_.state == kCsPost) { ++i_.ring_drop; ++i_.rev; } }
  // a usable sample protection evaluated outside a drive window (EndpointLatch::evalIdle, the same rising-edge rule as high_detached)
  void idle(const CurrentSample& c, float ma, float trip_ma) {
    const float a = ma < 0 ? -ma : ma;
    const bool hi = a >= trip_ma;
    const bool same = c.seq == last_seq_add_ && c.t_ms == last_t_add_;
    const float y = same ? last_lpf_ : NAN;
    if (hi && !sp_hi_) {
      if (sn_ < kCtSpikeCap) { sc_ = (uint8_t)((sh_ + sn_) % kCtSpikeCap); ++sn_; } else { sc_ = sh_; sh_ = (uint8_t)((sh_ + 1) % kCtSpikeCap); }
      ev_[sc_] = CurrentSpike(); ev_[sc_].t_start = c.t_ms; ev_[sc_].seq_start = c.seq; ++total_; sp_open_ = true;
    }
    if (hi) {
      CurrentSpike& e = ev_[sc_];
      e.t_last = c.t_ms; if (e.n < 0xFFFFu) ++e.n;
      if (a > e.peak_abs) { e.peak_abs = a; e.peak_pin = c.pin_mv; }
      if (y == y && !(y <= e.lpf_peak)) e.lpf_peak = y;
      if (!e.cross_n && y == y && y >= trip_ma) e.cross_n = e.n;
      if (same && last_replay_) e.replay = true;
      ++srev_;
    } else if (sp_hi_) { sp_open_ = false; ++srev_; }
    sp_hi_ = hi;
  }

  // ---- read side (caller holds the App state lock; bounded copies only)
  uint16_t rows() const { return (uint16_t)(i_.op ? i_.n_pre + i_.n_head + i_.n_tail + i_.n_post : 0); }
  void info(CurrentTraceInfo* o) const { *o = i_; }
  bool row(uint16_t k, CurrentTraceRow* o) const {
    if (k >= rows()) return false;
    if (k < i_.n_pre) { *o = pre_[k]; return true; }
    k = (uint16_t)(k - i_.n_pre);
    if (k < i_.n_head) { *o = head_[k]; return true; }
    k = (uint16_t)(k - i_.n_head);
    if (k < i_.n_tail) { *o = tail_[(uint8_t)((th_ + k) % kCtTail)]; return true; }
    k = (uint16_t)(k - i_.n_tail);
    *o = post_[k]; return true;
  }
  void page(uint16_t p, CurrentTracePage* o) const {
    o->info = i_; o->page = p; o->n = 0; o->first = (uint16_t)(p * kCtPageRows);
    const uint16_t n = rows();
    o->ok = o->first < n;
    if (!o->ok) return;
    for (uint16_t k = o->first; k < n && o->n < kCtPageRows; ++k) row(k, &o->rows[o->n++]);
  }
  void noise(CurrentNoiseInfo* o) const {
    o->srev = srev_; o->lpf = lp_; o->total = total_; o->n = sn_; o->open = sp_open_;
    for (uint8_t k = 0; k < sn_; ++k) o->ev[k] = ev_[(uint8_t)((sh_ + k) % kCtSpikeCap)];
  }

 private:
  void lpfUpdate(const CurrentSample& c, bool usable, float ma, bool replay, CurrentTraceRow* r) {
    if (replay) return;                               // a duplicate of an earlier / lost sample: never refreshes the filter
    if (!usable) { lpf_broken_ = true; return; }      // invalid / rail / unusable settings: held, not refreshed; the next usable re-seeds
    if (lp_.seeded && (int32_t)(c.seq - lp_.seq) <= 0) { ++lp_.skips; return; }   // older or repeated seq
    const float a = ma < 0 ? -ma : ma;
    const uint32_t dt = c.t_ms - lp_.t_ms;           // wrap-safe
    const bool cont = lp_.seeded && !lpf_broken_ && c.seq == lp_.seq + 1u && (int32_t)dt >= 0 && dt <= kCtLpfGapMs;
    if (cont) {
      const float k = 1.0f - expf(-(float)(dt ? dt : 1u) / (float)kCtLpfTauMs);
      lp_.y += k * (a - lp_.y); ++lp_.n; r->lpf_st = kClUpdated;
    } else {
      if (lp_.seeded) ++lp_.reseeds;
      lp_.y = a; lp_.n = 1; lp_.seeded = true; r->lpf_st = kClSeeded;
    }
    lp_.t_ms = c.t_ms; lp_.seq = c.seq; lpf_broken_ = false; r->lpf = lp_.y;
  }
  CurrentTraceInfo i_;
  CurrentTraceRow pre_[kCtPre], head_[kCtHead], tail_[kCtTail], post_[kCtPost];
  CurrentTraceRow ring_[kCtPre];   // rolling baseline (every consumed sample)
  uint8_t rh_ = 0, rn_ = 0, th_ = 0;
  CurrentTraceRow* last_ = nullptr;        // the trace row of the sample just added (verdict target)
  CurrentTraceRow* ring_last_ = nullptr;   // its rolling-baseline copy
  uint32_t last_seq_ = 0; bool have_seq_ = false;
  // filter and spike log
  CurrentLpfState lp_; bool lpf_broken_ = false;
  float last_lpf_ = NAN; uint32_t last_seq_add_ = 0, last_t_add_ = 0; bool last_replay_ = false;
  CurrentSpike ev_[kCtSpikeCap]; uint8_t sh_ = 0, sn_ = 0, sc_ = 0; bool sp_hi_ = false, sp_open_ = false; uint32_t total_ = 0, srev_ = 0;
};

}  // namespace pc
