// pc_sdlog.cpp -- see pc_sdlog.h. Read-only observer of the control stack; inert until `sdlog on` (Controller).
#include "pc_sdlog.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace pc {
namespace sdlog {

static const int32_t kEio = -5;

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

size_t frame(char* buf, size_t n, size_t cap) {
  if (!buf || n == 0 || n + 11 > cap) return 0;
  const uint32_t c = crc32(reinterpret_cast<const uint8_t*>(buf), n);
  static const char hx[] = "0123456789ABCDEF";
  buf[n] = '*';
  for (int i = 0; i < 8; ++i) buf[n + 1 + i] = hx[(c >> (28 - 4 * i)) & 0xF];
  buf[n + 9] = '\n';
  buf[n + 10] = 0;
  return n + 10;
}

bool Ring::attach(uint8_t* mem, uint32_t cap) {
  if (!mem || cap < 64 || (cap & (cap - 1))) return false;
  m_ = mem; cap_ = cap;
  head_.store(0); tail_.store(0); hw_.store(0);
  return true;
}

bool Ring::push(const char* p, uint32_t n) {
  if (!m_ || !n) return false;
  const uint32_t h = head_.load(std::memory_order_relaxed);
  const uint32_t t = tail_.load(std::memory_order_acquire);
  const uint32_t used = h - t;
  if (n > cap_ - used) return false;
  for (uint32_t i = 0; i < n; ++i) m_[(h + i) & (cap_ - 1)] = (uint8_t)p[i];
  head_.store(h + n, std::memory_order_release);
  const uint32_t u = used + n;
  if (u > hw_.load(std::memory_order_relaxed)) hw_.store(u, std::memory_order_relaxed);
  return true;
}

uint32_t Ring::peek(const uint8_t** p) const {
  const uint32_t t = tail_.load(std::memory_order_relaxed);
  const uint32_t h = head_.load(std::memory_order_acquire);
  const uint32_t n = h - t;
  if (!n) { *p = nullptr; return 0; }
  const uint32_t off = t & (cap_ - 1);
  const uint32_t till_end = cap_ - off;
  *p = m_ + off;
  return n < till_end ? n : till_end;
}

void Ring::consume(uint32_t n) { tail_.store(tail_.load(std::memory_order_relaxed) + n, std::memory_order_release); }

const char* wstateName(uint8_t s) {
  switch (s) {
    case kWIdle: return "idle";
    case kWNoCard: return "no_card";
    case kWOpen: return "open";
    case kWError: return "error";
    case kWPaused: return "paused";
  }
  return "?";
}

static void maxStore(std::atomic<uint32_t>& a, uint32_t v) { if (v > a.load(std::memory_order_relaxed)) a.store(v, std::memory_order_relaxed); }

// ---------------------------------------------------------------- Writer
Writer::Writer(Sink& sink, Ring& ring, ClockMs clk, void* clk_ctx, HeaderFn hdr, void* hdr_ctx, const WriterConfig& c)
    : sink_(sink), ring_(ring), clk_(clk), clk_ctx_(clk_ctx), hdr_(hdr), hdr_ctx_(hdr_ctx), c_(c) {}

void Writer::fail(int err, uint32_t t) {
  st_.last_err.store(err);
  if (open_) { if (sink_.close() != 0) st_.close_err.fetch_add(1); }
  if (mounted_) sink_.unmount();
  open_ = mounted_ = dirty_ = false;
  st_.state.store(kWError);
  retry_at_ = t + c_.remount_ms;
}

bool Writer::syncNow() {
  const uint32_t t0 = now();
  const int r = sink_.sync();
  const uint32_t dt = now() - t0;
  maxStore(st_.max_sync_ms, dt);
  if (dt >= c_.stall_ms) st_.stalls.fetch_add(1);
  if (r != 0) { st_.sync_err.fetch_add(1); fail(r, now()); return false; }
  st_.syncs.fetch_add(1);
  st_.synced_bytes.store(st_.bytes.load());
  st_.last_sync_ms.store(now());
  last_sync_at_ = now();
  dirty_ = false;
  return true;
}

bool Writer::openSegment(uint32_t t) {
  name_[0] = 0;
  if (!sink_.openNew(name_, sizeof name_)) {
    st_.open_fail.fetch_add(1);
    fail(kEio, t);
    return false;
  }
  open_ = true;
  const uint32_t seg = st_.segment.load() + 1;
  st_.segment.store(seg);
  st_.files.fetch_add(1);
  char h[480];
  size_t n = hdr_ ? hdr_(h, sizeof h - 12, seg, name_, t, hdr_ctx_) : 0;
  n = n ? frame(h, n, sizeof h) : 0;
  if (!n) { fail(kEio, t); return false; }
  uint32_t off = 0;
  while (off < n) {
    const int32_t w = sink_.write(reinterpret_cast<const uint8_t*>(h) + off, (uint32_t)(n - off));
    if (w <= 0) { st_.write_err.fetch_add(1); fail(w < 0 ? w : kEio, now()); return false; }
    if ((uint32_t)w < n - off) st_.short_writes.fetch_add(1);
    off += (uint32_t)w;
    st_.bytes.fetch_add((uint32_t)w);
  }
  dirty_ = true;
  st_.state.store(kWOpen);
  return syncNow();   // the header (boot / reset identity) is a critical checkpoint
}

void Writer::service(uint32_t critical, bool pause) {
  const uint32_t t = now();
  if (pause) {
    bool failed = false;
    if (open_) {
      if (dirty_) failed = !syncNow();   // a failed sync already closed/unmounted and recorded the error
      if (open_) { if (sink_.close() != 0) { st_.close_err.fetch_add(1); failed = true; } open_ = false; }
    }
    if (mounted_) { sink_.unmount(); mounted_ = false; }
    st_.state.store(failed || st_.state.load() == kWError ? kWError : kWPaused);   // never hide an error behind "paused"
    retry_at_ = 0;
    return;
  }
  if (!mounted_) {
    if (retry_at_ && (int32_t)(t - retry_at_) < 0) return;
    st_.mounts.fetch_add(1);
    if (!sink_.mount()) {
      st_.mount_fail.fetch_add(1);
      st_.state.store(kWNoCard);
      retry_at_ = t + c_.remount_ms;
      return;
    }
    mounted_ = true;
  }
  if (!open_ && !openSegment(t)) return;
  uint32_t budget = c_.budget;
  const uint32_t t_loop = now();
  // Bounded per call by bytes AND time, so a slow card returns control to the caller (drain deadline, pause) regularly.
  while (budget && (int32_t)(now() - t_loop) < (int32_t)c_.stall_ms) {
    const uint8_t* p = nullptr;
    uint32_t n = ring_.peek(&p);
    if (!n) break;
    if (n > c_.chunk) n = c_.chunk;
    if (n > budget) n = budget;
    const uint32_t t0 = now();
    const int32_t w = sink_.write(p, n);
    const uint32_t dt = now() - t0;
    maxStore(st_.max_write_ms, dt);
    if (dt >= c_.stall_ms) st_.stalls.fetch_add(1);
    if (w <= 0) { st_.write_err.fetch_add(1); fail(w < 0 ? w : kEio, now()); return; }
    if ((uint32_t)w < n) st_.short_writes.fetch_add(1);
    ring_.consume((uint32_t)w);
    st_.bytes.fetch_add((uint32_t)w);
    budget -= (uint32_t)w;
    dirty_ = true;
  }
  if (!dirty_) return;
  const bool crit = critical != synced_critical_ && ring_.used() == 0;
  if (crit || (int32_t)(now() - last_sync_at_) >= (int32_t)c_.sync_ms) {
    if (syncNow() && crit) synced_critical_ = critical;
  }
}

// ---------------------------------------------------------------- Sampler
Sampler::Sampler(App& app, Ring& ring, const WriterStats* ws, const SamplerConfig& c) : app_(app), ring_(ring), ws_(ws), c_(c) {}

bool Sampler::emit(char* buf, size_t n, bool critical) {
  if (n == 0) { ++dropped_; return false; }
  const size_t f = frame(buf, n, 600);
  if (!f || !ring_.push(buf, (uint32_t)f)) { ++dropped_; return false; }
  if (critical) critical_.fetch_add(1, std::memory_order_release);
  return true;
}

static int clampN(int n, size_t cap) { return n < 0 ? 0 : (size_t)n >= cap ? 0 : n; }

static const char* endName(const Snapshot& s, const TuneStatus& ts, bool tune_seen) {
  if (s.fault != Fault::None || s.state == RunState::Fault) return "FAULT";
  if (tune_seen) {
    if (ts.phase == TunePhase::Review) return "TUNE_REVIEW";
    if (ts.phase == TunePhase::Failed) return "TUNE_FAILED";
    if (ts.phase == TunePhase::Cancelled) return "TUNE_CANCELLED";
  }
  switch (s.last_stop) {
    case StopReason::Complete: return "COMPLETE";
    case StopReason::User: case StopReason::Button: case StopReason::Console: case StopReason::Back: case StopReason::Remote:
      return "STOPPED";
    case StopReason::Timed: return "TIMED";
    case StopReason::Goal: return "GOAL";
    case StopReason::Replaced: return "REPLACED";
    case StopReason::Fault: return "FAULT";
    default: return "ENDED";
  }
}

void Sampler::sample(uint32_t now) {
  (void)now;
  Snapshot s;
  app_.getSnapshot(&s);
  const TuneStatus ts = app_.tune();
  const bool tune_run = tunePhaseRunning(ts.phase);
  const bool active = s.state == RunState::Run || s.state == RunState::Jog || s.state == RunState::Cal || s.servo_attached ||
                      s.move_dir != 0 || s.pend_kind != 0 || tune_run;
  const uint32_t sr = app_.stopRequests(), se = app_.stopEpoch();
  const uint8_t st = (uint8_t)s.state, flt = (uint8_t)s.fault, ls = (uint8_t)s.last_stop, tph = (uint8_t)ts.phase;
  char b[600];
  int n;
  if (active && !active_) {
    run_ = ++runs_; run_t0_ = s.now_ms; peak_ = 0; tph_ = tph; run_tune_ = false;
    n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"E\",\"t\":%u,\"r\":%u,\"ev\":\"start\",\"st\":%u,\"src\":%u,\"tph\":%u,\"pk\":%u,\"tg\":%.2f,\"vk\":%u,\"sr\":%u,\"se\":%u}",
                 (unsigned)++seq_, (unsigned)s.now_ms, (unsigned)run_, st, (unsigned)s.source, tph, (unsigned)s.pend_kind,
                 (double)s.target_mmh2o, (unsigned)s.valve.kind, (unsigned)sr, (unsigned)se);
    emit(b, clampN(n, sizeof b - 12), true);
  }
  if (active && s.cur_valid) peak_ = fmaxf(peak_, fabsf(s.current_ma));
  if (active && tune_run) run_tune_ = true;
  if (started_ && active_) {
    // transition events inside or at the end of a run (fault / latch / STOP request are critical checkpoints)
    if (flt != flt_) {
      n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"E\",\"t\":%u,\"r\":%u,\"ev\":\"fault\",\"flt\":%u,\"was\":%u}", (unsigned)++seq_,
                   (unsigned)s.now_ms, (unsigned)run_, flt, flt_);
      emit(b, clampN(n, sizeof b - 12), true);
    }
    if (s.trip_open_blocked != tob_ || s.trip_close_blocked != tcb_) {
      n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"E\",\"t\":%u,\"r\":%u,\"ev\":\"trip\",\"to\":%d,\"tc\":%d,\"i\":%.1f,\"pkma\":%.1f}", (unsigned)++seq_,
                   (unsigned)s.now_ms, (unsigned)run_, (int)s.trip_open_blocked, (int)s.trip_close_blocked, (double)s.current_ma, (double)s.peak_ma);
      emit(b, clampN(n, sizeof b - 12), true);
    }
    if (sr != sr_ || ls != ls_) {
      n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"E\",\"t\":%u,\"r\":%u,\"ev\":\"stop\",\"sr\":%u,\"se\":%u,\"ls\":%u}", (unsigned)++seq_,
                   (unsigned)s.now_ms, (unsigned)run_, (unsigned)sr, (unsigned)se, ls);
      emit(b, clampN(n, sizeof b - 12), true);
    }
    if (tph != tph_) {
      n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"E\",\"t\":%u,\"r\":%u,\"ev\":\"tune_phase\",\"tph\":%u,\"was\":%u}", (unsigned)++seq_,
                   (unsigned)s.now_ms, (unsigned)run_, tph, tph_);
      emit(b, clampN(n, sizeof b - 12), false);
    }
  }
  char pbuf[16], ibuf[16];
  if (s.pressure_valid) snprintf(pbuf, sizeof pbuf, "%.2f", (double)s.pressure_mmh2o); else strcpy(pbuf, "null");
  if (s.cur_valid) snprintf(ibuf, sizeof ibuf, "%.1f", (double)s.current_ma); else strcpy(ibuf, "null");
  n = snprintf(b, sizeof b,
               "{\"q\":%u,\"k\":\"S\",\"t\":%u,\"r\":%u,\"st\":%u,\"src\":%u,\"flt\":%u,\"ls\":%u,\"p\":%s,\"pa\":%u,\"tg\":%.2f,"
               "\"i\":%s,\"us\":%d,\"md\":%d,\"att\":%d,\"to\":%d,\"tc\":%d,\"tph\":%u,\"pk\":%u,\"sr\":%u,\"se\":%u,\"dr\":%u}",
               (unsigned)++seq_, (unsigned)s.now_ms, (unsigned)run_, st, (unsigned)s.source, flt, ls, pbuf,
               (unsigned)(s.pressure_age_ms > 99999u ? 99999u : s.pressure_age_ms), (double)s.target_mmh2o, ibuf, (int)s.servo_us,
               (int)s.move_dir, (int)s.servo_attached, (int)s.trip_open_blocked, (int)s.trip_close_blocked, tph, (unsigned)s.pend_kind,
               (unsigned)sr, (unsigned)se, (unsigned)dropped_);
  emit(b, clampN(n, sizeof b - 12), false);
  if (!active && active_) {
    const bool tune_seen = run_tune_;
    n = snprintf(b, sizeof b,
                 "{\"q\":%u,\"k\":\"T\",\"t\":%u,\"r\":%u,\"end\":\"%s\",\"dur\":%u,\"st\":%u,\"ls\":%u,\"flt\":%u,\"tph\":%u,\"tq\":%u,"
                 "\"lim\":%d,\"lc\":%d,\"fd\":%u,\"pers\":%u,\"to\":%d,\"tc\":%d,\"nto\":%u,\"ntc\":%u,\"pkma\":%.1f,\"vo\":%u,\"vms\":%u,"
                 "\"sr\":%u,\"se\":%u,\"dr\":%u}",
                 (unsigned)++seq_, (unsigned)s.now_ms, (unsigned)run_, endName(s, ts, tune_seen), (unsigned)(s.now_ms - run_t0_), st, ls, flt, tph,
                 (unsigned)ts.quality, (int)ts.limited, (int)ts.low_confidence, (unsigned)ts.fitted_dirs, (unsigned)ts.persistence,
                 (int)s.trip_open_blocked, (int)s.trip_close_blocked, (unsigned)s.trips_open, (unsigned)s.trips_close, (double)peak_,
                 (unsigned)s.valve.outcome, (unsigned)s.valve.drive_ms, (unsigned)sr, (unsigned)se, (unsigned)dropped_);
    emit(b, clampN(n, sizeof b - 12), true);
    trace_pending_from_ = s.now_ms ? s.now_ms : 1;
    run_ = 0;
  }
  active_ = active; started_ = true;
  st_ = st; flt_ = flt; ls_ = ls; if (active) tph_ = tph; tob_ = s.trip_open_blocked; tcb_ = s.trip_close_blocked; sr_ = sr; se_ = se;
  if (hook_) hook_(seq_, s.now_ms, run_, active, hook_ctx_);
}

void Sampler::status(uint32_t now) {
  char b[600];
  const WriterStats* w = ws_;
  const int n = snprintf(b, sizeof b,
      "{\"q\":%u,\"k\":\"W\",\"t\":%u,\"ws\":\"%s\",\"seg\":%u,\"files\":%u,\"mnt\":%u,\"mntf\":%u,\"opf\":%u,\"by\":%u,\"sby\":%u,\"sy\":%u,"
      "\"we\":%u,\"sw\":%u,\"se\":%u,\"ce\":%u,\"err\":%d,\"mw\":%u,\"ms\":%u,\"stl\":%u,\"ru\":%u,\"rc\":%u,\"rh\":%u,\"dr\":%u,\"pd\":%u}",
      (unsigned)++seq_, (unsigned)now, w ? wstateName(w->state.load()) : "none", w ? (unsigned)w->segment.load() : 0u,
      w ? (unsigned)w->files.load() : 0u, w ? (unsigned)w->mounts.load() : 0u, w ? (unsigned)w->mount_fail.load() : 0u,
      w ? (unsigned)w->open_fail.load() : 0u, w ? (unsigned)w->bytes.load() : 0u, w ? (unsigned)w->synced_bytes.load() : 0u,
      w ? (unsigned)w->syncs.load() : 0u, w ? (unsigned)w->write_err.load() : 0u, w ? (unsigned)w->short_writes.load() : 0u,
      w ? (unsigned)w->sync_err.load() : 0u, w ? (unsigned)w->close_err.load() : 0u, w ? (int)w->last_err.load() : 0,
      w ? (unsigned)w->max_write_ms.load() : 0u, w ? (unsigned)w->max_sync_ms.load() : 0u, w ? (unsigned)w->stalls.load() : 0u,
      (unsigned)ring_.used(), (unsigned)ring_.cap(), (unsigned)ring_.highWater(), (unsigned)dropped_, (unsigned)app_.pressureDrops());
  emit(b, clampN(n, sizeof b - 12), false);
}

void Sampler::traceStep(uint32_t now) {
  (void)now;
  char b[600];
  int n;
  if (trace_dir_ < 0) {
    if (!trace_pending_from_ || active_) return;
    TuneTraceInfo info;
    app_.getTraceInfo(&info);
    if (!info.run || info.run == trace_done_run_ || info.active) { trace_pending_from_ = 0; return; }
    trace_run_ = info.run; trace_dir_ = 0; trace_off_ = 0; trace_pending_from_ = 0;
    for (int d = 0; d < 2; ++d) {
      const TrSummary& m = info.d[d];
      n = snprintf(b, sizeof b,
          "{\"q\":%u,\"k\":\"X\",\"tr\":%u,\"dir\":%d,\"ev\":\"sum\",\"st\":%u,\"why\":%u,\"org\":%u,\"n\":%u,\"pre\":%u,\"over\":%u,\"dup\":%u,"
          "\"stale\":%u,\"inval\":%u,\"miss\":%u,\"cs\":%u,\"ce\":%u,\"cd\":%u,\"hce\":%d,\"hcd\":%d}",
          (unsigned)++seq_, (unsigned)info.run, d, (unsigned)m.st, (unsigned)m.why, (unsigned)m.org, (unsigned)m.n, (unsigned)m.pre_n,
          (unsigned)m.over, (unsigned)m.dup, (unsigned)m.stale, (unsigned)m.inval, (unsigned)m.miss, (unsigned)m.cs, (unsigned)m.ce,
          (unsigned)m.cd, (int)m.have_ce, (int)m.have_cd);
      emit(b, clampN(n, sizeof b - 12), true);
    }
  }
  for (int k = 0; k < c_.pages_per_tick && trace_dir_ >= 0; ++k) {
    // Backpressure: copy the next page only when a full record fits; otherwise resume on a later tick (no row is dropped).
    if (ring_.cap() - ring_.used() < 2 * 600) return;
    TuneTracePage pg;
    app_.getTracePage(trace_dir_, true, trace_run_, trace_off_, &pg);
    if (pg.err == kTrUnavailable || (pg.err == kTrOk && pg.cnt == 0)) {
      if (++trace_dir_ > 1) goto done;
      trace_off_ = 0;
      continue;
    }
    if (pg.err != kTrOk) {
      n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"X\",\"tr\":%u,\"dir\":%d,\"ev\":\"abort\",\"err\":%u,\"off\":%u}", (unsigned)++seq_,
                   (unsigned)trace_run_, (int)trace_dir_, (unsigned)pg.err, (unsigned)trace_off_);
      emit(b, clampN(n, sizeof b - 12), true);
      trace_dir_ = -1;
      trace_done_run_ = trace_run_;
      return;
    }
    // one page = up to 16 rows: [t_ms, seq, mm, lag_ms, flg, miss]
    n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"R\",\"tr\":%u,\"dir\":%d,\"off\":%u,\"rows\":[", (unsigned)++seq_, (unsigned)trace_run_,
                 (int)trace_dir_, (unsigned)pg.off);
    // Only whole rows that fit are written; the offset advances by exactly the rows written, so the rest follow next time.
    int written = 0;
    for (int i = 0; i < pg.cnt && n > 0; ++i) {
      const TrRow& r = pg.rows[i];
      char row[64];
      const int rn = snprintf(row, sizeof row, "%s[%u,%u,%.2f,%d,%u,%u]", i ? "," : "", (unsigned)r.t_ms, (unsigned)r.seq, (double)r.mm,
                              (int)r.lag_ms, (unsigned)r.flg, (unsigned)r.miss);
      if (rn <= 0 || (size_t)rn >= sizeof row) {   // unformattable row (e.g. a non-finite or huge value): count it lost, move on
        if (written == 0) { ++dropped_; trace_off_ += 1; publish(); return; }
        break;
      }
      if ((size_t)(n + rn) + 2 + 12 >= sizeof b) break;
      memcpy(b + n, row, (size_t)rn); n += rn; b[n] = 0;
      ++written;
    }
    if (written == 0) n = 0; else n += snprintf(b + n, sizeof b - n, "]}");
    if (!emit(b, clampN(n, sizeof b - 12), false)) return;   // dropped (counted): retry this offset on a later tick
    trace_off_ += (uint32_t)written;
    if (pg.last && written == pg.cnt) { if (++trace_dir_ > 1) goto done; trace_off_ = 0; }
  }
  return;
done:
  n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"X\",\"tr\":%u,\"ev\":\"done\"}", (unsigned)++seq_, (unsigned)trace_run_);
  emit(b, clampN(n, sizeof b - 12), true);
  trace_dir_ = -1;
  trace_done_run_ = trace_run_;
}

void Sampler::publish() {
  pub_seq_.store(seq_, std::memory_order_relaxed);
  pub_dropped_.store(dropped_, std::memory_order_relaxed);
  pub_run_.store(run_, std::memory_order_relaxed);
}

void Sampler::tick(uint32_t now) {
  if (!started_) { next_ = now; next_status_ = now; }
  traceStep(now);
  // A lock-free change (output became active / a STOP request) samples immediately instead of waiting for idle_ms.
  const bool wake = (app_.controlActive() && !active_) || (started_ && app_.stopRequests() != sr_);
  if (wake || (int32_t)(now - next_) >= 0) {
    sample(now);
    next_ = now + (active_ ? c_.active_ms : c_.idle_ms);
  }
  if ((int32_t)(now - next_status_) >= 0) {
    status(now);
    next_status_ = now + c_.status_ms;
  }
  publish();
}


void Sampler::restart() {
  started_ = false; active_ = false; run_tune_ = false; run_ = 0; peak_ = 0;
  trace_dir_ = -1; trace_off_ = 0; trace_pending_from_ = 0;
  sr_ = app_.stopRequests(); se_ = app_.stopEpoch();
}

bool Sampler::mark(char k, uint32_t now, uint32_t session, const char* why) {
  char b[160];
  const int n = snprintf(b, sizeof b, "{\"q\":%u,\"k\":\"%c\",\"t\":%u,\"ses\":%u,\"why\":\"%s\",\"r\":%u,\"dr\":%u}", (unsigned)++seq_, k,
                         (unsigned)now, (unsigned)session, why, (unsigned)run_, (unsigned)dropped_);
  if (n <= 0 || (size_t)n >= sizeof b - 12) { ++dropped_; publish(); return false; }
  const size_t f = frame(b, (size_t)n, sizeof b);
  if (!f || !ring_.push(b, (uint32_t)f)) { ++dropped_; publish(); return false; }
  critical_.fetch_add(1, std::memory_order_release);
  publish();
  return true;
}

// ---------------------------------------------------------------- Controller
const char* phaseName(uint8_t p) {
  switch (p) { case kOff: return "off"; case kStarting: return "starting"; case kRunning: return "on"; case kStopping: return "stopping";
               case kDraining: return "draining"; }
  return "?";
}
const char* onResultName(uint8_t r) {
  switch (r) { case kOnOk: return "ok"; case kOnAlready: return "already on"; case kOnBusy: return "busy (previous session draining)";
               case kOnNotStopped: return "not stopped (stop, wait idle, then retry)"; case kOnStaleEpoch: return "stale input epoch (STOP during line)";
               case kOnNoResources: return "no memory or task"; }
  return "?";
}

Controller::Controller(App& app, Sink& sink, Platform& plat, ClockMs clk, void* clk_ctx, HeaderFn hdr, void* hdr_ctx,
                       const SamplerConfig& sc, const WriterConfig& wc, uint32_t drain_ms)
    : app_(app), plat_(plat), w_(sink, ring_, clk, clk_ctx, hdr, hdr_ctx, wc), s_(app, ring_, &w_.stats(), sc), drain_ms_(drain_ms) {}

OnResult Controller::on(uint32_t line_epoch) {
  const uint8_t p = ph_.load();
  OnResult r = kOnOk;
  if (p == kRunning || p == kStarting) r = kOnAlready;
  else if (p != kOff) r = kOnBusy;
  else if (line_epoch != app_.inputEpoch()) r = kOnStaleEpoch;
  else {
    Snapshot s;
    app_.getSnapshot(&s);
    const TuneStatus ts = app_.tune();
    if (s.state != RunState::Stopped || s.servo_attached || s.move_dir != 0 || s.pend_kind != 0 || app_.controlActive() ||
        tunePhaseRunning(ts.phase) || app_.maintenanceActive() || app_.otaHoldActive())
      r = kOnNotStopped;
  }
  if (r == kOnOk && !prepared_) {
    uint8_t* m = nullptr; uint32_t cap = 0;
    if (!plat_.prepare(&m, &cap) || !ring_.attach(m, cap)) r = kOnNoResources;
    else prepared_ = true;
  }
  if (r == kOnOk) {
    session_.fetch_add(1);
    uint8_t e = kOff;
    if (!ph_.compare_exchange_strong(e, kStarting)) r = kOnBusy;
  }
  if (r != kOnOk && r != kOnAlready) refused_.fetch_add(1);
  return r;
}

OffResult Controller::off(uint32_t now) {
  for (int i = 0; i < 4; ++i) {
    uint8_t p = ph_.load();
    if (p == kStarting) { if (ph_.compare_exchange_strong(p, kOff)) return kOffCancelledBeforeStart; continue; }   // nothing produced yet
    if (p == kRunning) { t_off_req_.store(now); if (ph_.compare_exchange_strong(p, kStopping)) return kOffRequested; continue; }
    return kOffNotActive;   // already off / stopping / draining
  }
  return kOffNotActive;
}

void Controller::samplerStep(uint32_t now) {
  const uint8_t p = ph_.load();
  if (p == kRunning) {
    const uint32_t ses = session_.load();
    if (s_session_ != ses) { s_session_ = ses; s_.restart(); s_.mark('O', now, ses, "usb_on"); }
    s_.tick(now);
  } else if (p == kStopping) {
    z_ok_.store(s_.mark('Z', now, session_.load(), "usb_off"));
    ph_.store(kDraining);   // the sampler produces nothing more in this session
  }
}

void Controller::writerStep(uint32_t now) {
  const uint8_t p = ph_.load();
  if (p == kStarting) {
    ring_.reset();   // both roles idle: the sampler only produces in kRunning, set below
    base_bytes_ = w_.stats().bytes.load(); base_close_err_ = w_.stats().close_err.load(); base_drops_ = s_.dropped();
    base_werr_ = w_.stats().write_err.load(); base_serr_ = w_.stats().sync_err.load(); base_operr_ = w_.stats().open_fail.load();
    draining_ = false;
    uint8_t e = kStarting;
    ph_.compare_exchange_strong(e, kRunning);
    return;
  }
  if (p == kRunning || p == kStopping) { w_.service(s_.critical(), app_.otaHoldActive()); return; }
  if (p != kDraining) return;
  if (!draining_) { draining_ = true; drain_t0_ = now; }
  const bool ota = app_.otaHoldActive();   // an OTA admission releases the card at once, as in Running
  if (w_.mounted() && !ota) w_.service(s_.critical(), false);
  const bool done = ring_.used() == 0 && w_.clean();
  const bool give_up = ota || !w_.mounted() || (int32_t)(now - drain_t0_) >= (int32_t)drain_ms_;
  if (!done && !give_up) return;
  const uint32_t discarded = ring_.used();
  if (discarded) ring_.discardAll();
  const uint8_t state_before = w_.stats().state.load();
  w_.service(s_.critical(), true);   // sync if dirty, close, unmount
  const WriterStats& st = w_.stats();
  OffReceipt r;
  r.session = session_.load(); r.t_req = t_off_req_.load(); r.t_done = now; r.seq_last = s_.seq();
  r.bytes = st.bytes.load() - base_bytes_;
  const uint32_t sy = st.synced_bytes.load();
  r.synced = sy >= base_bytes_ ? sy - base_bytes_ : 0;
  r.dropped = s_.dropped() - base_drops_;
  r.discarded = discarded;
  r.close_err = st.close_err.load() - base_close_err_;
  r.last_err = st.last_err.load();
  r.wstate = st.state.load() == kWError ? kWError : state_before;
  r.write_err = st.write_err.load() - base_werr_; r.sync_err = st.sync_err.load() - base_serr_; r.open_fail = st.open_fail.load() - base_operr_;
  r.z_written = z_ok_.load();
  r.complete = r.z_written && discarded == 0 && r.dropped == 0 && r.close_err == 0 && r.write_err == 0 && r.sync_err == 0 &&
               r.open_fail == 0 && st.state.load() != kWError && st.bytes.load() == sy && r.bytes > 0;
  const int8_t cur = receipt_idx_.load(std::memory_order_relaxed);
  const int8_t nxt = cur == 0 ? 1 : 0;
  receipts_[nxt] = r;
  receipt_idx_.store(nxt, std::memory_order_release);
  draining_ = false;
  ph_.store(kOff);
}

// The published slot is only rewritten two session-ends later; a session lasts far longer than this copy.
bool Controller::lastReceipt(OffReceipt* out) const {
  const int8_t i = receipt_idx_.load(std::memory_order_acquire);
  if (i < 0) return false;
  *out = receipts_[i];
  return true;
}


static bool statusJson(Controller& c, uint32_t now, const NativeInfo* ni, char* out, size_t cap) {
  const WriterStats& w = c.stats();
  const uint32_t ls = w.last_sync_ms.load();
  int n = snprintf(out, cap,
      "{\"ok\":true,\"sdlog\":\"%s\",\"session\":%u,\"card\":\"%s\",\"seg\":%u,\"file_index\":%u,\"bytes\":%u,\"synced\":%u,\"syncs\":%u,"
      "\"sync_age_ms\":%d,\"seq\":%u,\"run\":%u,\"dropped\":%u,\"mount_fail\":%u,\"open_fail\":%u,\"write_err\":%u,\"sync_err\":%u,"
      "\"close_err\":%u,\"err\":%d,\"errno\":%d,\"stalls\":%u,\"max_write_ms\":%u,\"max_sync_ms\":%u,\"ring_used\":%u,\"ring_cap\":%u,"
      "\"ring_hw\":%u,\"on_refused\":%u,\"boot\":\"%08x\",\"bc\":%u,\"rr\":%d,\"stack_free_s\":%d,\"stack_free_w\":%d",
      phaseName(c.phase()), (unsigned)c.session(), c.prepared() ? wstateName(w.state.load()) : "untouched", (unsigned)w.segment.load(),
      ni ? (unsigned)ni->file_index : 0u, (unsigned)w.bytes.load(), (unsigned)w.synced_bytes.load(), (unsigned)w.syncs.load(),
      ls ? (int)(now - ls) : -1, (unsigned)c.sampler().seq(), (unsigned)c.sampler().runId(), (unsigned)c.sampler().dropped(),
      (unsigned)w.mount_fail.load(), (unsigned)w.open_fail.load(), (unsigned)w.write_err.load(), (unsigned)w.sync_err.load(),
      (unsigned)w.close_err.load(), (int)w.last_err.load(), ni ? (int)ni->sink_errno : 0, (unsigned)w.stalls.load(),
      (unsigned)w.max_write_ms.load(), (unsigned)w.max_sync_ms.load(), (unsigned)c.ring().used(), (unsigned)c.ring().cap(),
      (unsigned)c.ring().highWater(), (unsigned)c.onRefusals(), ni ? (unsigned)ni->boot : 0u, ni ? (unsigned)ni->boot_count : 0u,
      ni ? (int)ni->reset_reason : -1, ni ? (int)ni->stack_free_s : -1, ni ? (int)ni->stack_free_w : -1);
  if (n <= 0 || (size_t)n >= cap) return false;
  OffReceipt r;
  if (c.lastReceipt(&r)) {
    n += snprintf(out + n, cap - n,
        ",\"last_off\":{\"session\":%u,\"complete\":%s,\"z_written\":%s,\"bytes\":%u,\"synced\":%u,\"dropped\":%u,\"discarded\":%u,"
        "\"write_err\":%u,\"sync_err\":%u,\"open_fail\":%u,\"close_err\":%u,\"err\":%d,\"card\":\"%s\",\"t_req\":%u,\"t_done\":%u,\"seq_last\":%u}}",
        (unsigned)r.session, r.complete ? "true" : "false", r.z_written ? "true" : "false", (unsigned)r.bytes, (unsigned)r.synced,
        (unsigned)r.dropped, (unsigned)r.discarded, (unsigned)r.write_err, (unsigned)r.sync_err, (unsigned)r.open_fail, (unsigned)r.close_err,
        (int)r.last_err, wstateName(r.wstate), (unsigned)r.t_req, (unsigned)r.t_done, (unsigned)r.seq_last);
  } else {
    n += snprintf(out + n, cap - n, ",\"last_off\":null}");
  }
  return n > 0 && (size_t)n < cap;
}

bool consoleCommand(Controller& c, int argc, char** argv, uint32_t line_epoch, uint32_t now, const NativeInfo* ni, char* out, size_t cap) {
  if (argc == 1 || (argc == 2 && !strcmp(argv[1], "status"))) return statusJson(c, now, ni, out, cap);
  int n = -1;
  if (argc == 2 && !strcmp(argv[1], "on")) {
    const OnResult r = c.on(line_epoch);
    if (r == kOnOk || r == kOnAlready)
      n = snprintf(out, cap, "{\"ok\":true,\"sdlog\":\"%s\",\"session\":%u,\"result\":\"%s\",\"card\":\"pending: see sdlog status\"}",
                   phaseName(c.phase()), (unsigned)c.session(), onResultName(r));
    else
      n = snprintf(out, cap, "{\"ok\":false,\"err\":\"%s\",\"sdlog\":\"%s\"}", onResultName(r), phaseName(c.phase()));
  } else if (argc == 2 && !strcmp(argv[1], "off")) {
    const OffResult o = c.off(now);
    const char* what = o == kOffRequested ? "requested" : o == kOffCancelledBeforeStart ? "cancelled_before_start" : "not_active";
    n = snprintf(out, cap, "{\"ok\":true,\"sdlog\":\"%s\",\"session\":%u,\"off\":\"%s\"%s}", phaseName(c.phase()), (unsigned)c.session(),
                 what, o == kOffRequested ? ",\"receipt\":\"sdlog status last_off after draining\"" : "");
  } else {
    n = snprintf(out, cap, "{\"ok\":false,\"err\":\"usage: sdlog [status|on|off]\"}");
  }
  return n > 0 && (size_t)n < cap;
}

}  // namespace sdlog
}  // namespace pc
