// pc_sdlog.h -- USB-independent SD diagnostic telemetry for valve / Tune trials (v0.1.50: runtime toggle, default OFF per boot).
// Enabled only by the local console command `sdlog on` (Controller below); nothing is allocated, created or mounted before that.
//
// Read-only observer of the unchanged control stack. It never starts, stops, saves, applies or arms anything:
// it only calls the existing bounded locked-copy getters (getSnapshot, tune, getTraceInfo, getTracePage) and the
// lock-free stopRequests()/stopEpoch()/pressureDrops(). Safety (local STOP, current/pressure/endpoint cutoffs,
// native finite expiry, no auto-restart, explicit-only PID Save) stays entirely in the unchanged Engine/App/HAL.
//
// Two roles on two tasks, joined by a lock-free single-producer/single-consumer byte ring:
//   Sampler (producer)  formats CRC-framed text records from locked copies; never touches storage; a full ring
//                       drops the record (counted, its sequence number is consumed so the reader sees the gap).
//   Writer  (consumer)  drains the ring to a Sink (the SD card on target); may block in SD/SPI for as long as the
//                       driver allows without delaying the sampler or any control task. It flushes (fsync) after
//                       every critical record (run start/end, fault, STOP, trace dump) and at least every sync_ms.
//
// Record framing (one line): <json>*<CRC32 of the json bytes, 8 upper-case hex>\n  -- a torn tail is detectable;
// everything before the first invalid line is a recoverable flushed prefix. Files are created exclusively (never
// truncated, renamed, deleted or appended across mounts); product settings / NVS are never written.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <atomic>
#include "pc_app.h"

namespace pc {
namespace sdlog {

static const char kSchema[] = "pc-sdlog/1";

uint32_t crc32(const uint8_t* p, size_t n);
// Appends "*XXXXXXXX\n" after the n json bytes in buf. Returns the framed length or 0 if cap is too small.
size_t frame(char* buf, size_t n, size_t cap);

// Lock-free SPSC ring of bytes. Capacity must be a power of two. push() is all-or-nothing.
class Ring {
 public:
  bool attach(uint8_t* mem, uint32_t cap);
  bool push(const char* p, uint32_t n);
  uint32_t peek(const uint8_t** p) const;   // contiguous readable bytes (consumer)
  void consume(uint32_t n);                 // consumer
  uint32_t used() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
  uint32_t cap() const { return cap_; }
  uint32_t highWater() const { return hw_.load(std::memory_order_relaxed); }
  void reset() { head_.store(0); tail_.store(0); }   // only while neither producer nor consumer runs (Controller kStarting)
  void discardAll() { tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release); }   // consumer only
 private:
  uint8_t* m_ = nullptr;
  uint32_t cap_ = 0;
  std::atomic<uint32_t> head_{0}, tail_{0}, hw_{0};
};

// Storage seam. Production: POSIX on the FatFs VFS mount (/sd). Host: in-memory fault-injecting fake.
class Sink {
 public:
  virtual ~Sink() {}
  virtual bool mount() = 0;                               // true: a card volume is usable
  virtual void unmount() = 0;
  virtual bool openNew(char* name, size_t cap) = 0;       // exclusive create of a NEW file; never truncate/overwrite
  virtual int32_t write(const uint8_t* p, uint32_t n) = 0;// bytes accepted (may be short) or -errno
  virtual int sync() = 0;                                 // 0 or -errno (fsync -> FatFs f_sync)
  virtual int close() = 0;                                // 0 or -errno
};

enum WState : uint8_t { kWIdle = 0, kWNoCard, kWOpen, kWError, kWPaused };
const char* wstateName(uint8_t s);

struct WriterStats {
  std::atomic<uint8_t> state{kWIdle};
  std::atomic<uint32_t> files{0}, mounts{0}, mount_fail{0}, open_fail{0};
  std::atomic<uint32_t> bytes{0}, synced_bytes{0}, syncs{0};
  std::atomic<uint32_t> write_err{0}, short_writes{0}, sync_err{0}, close_err{0};
  std::atomic<int32_t> last_err{0};
  std::atomic<uint32_t> max_write_ms{0}, max_sync_ms{0}, stalls{0}, last_sync_ms{0};
  std::atomic<uint32_t> segment{0};
};

typedef uint32_t (*ClockMs)(void* ctx);
// Writes the header json (without framing) for a new file segment. Returns length or 0.
typedef size_t (*HeaderFn)(char* buf, size_t cap, uint32_t segment, const char* file, uint32_t now, void* ctx);

struct WriterConfig {
  uint32_t sync_ms = 1000;        // max time a written byte stays unsynced (bounded loss on power removal)
  uint32_t chunk = 1024;          // max bytes per write() call
  uint32_t budget = 4096;         // max bytes per service() call
  uint32_t stall_ms = 500;        // a single write/sync at or above this is counted as a stall
  uint32_t remount_ms = 5000;     // retry period without a card / after an error
};

class Writer {
 public:
  Writer(Sink& sink, Ring& ring, ClockMs clk, void* clk_ctx, HeaderFn hdr, void* hdr_ctx, const WriterConfig& c = WriterConfig());
  // One bounded step. critical = the sampler's critical counter (records needing an immediate sync).
  // pause = release the card (e.g. during OTA): sync+close+unmount, keep the ring.
  void service(uint32_t critical, bool pause);
  const WriterStats& stats() const { return st_; }
  const char* fileName() const { return name_; }
  bool clean() const { return !dirty_; }
  bool mounted() const { return mounted_; }
 private:
  bool openSegment(uint32_t now);
  void fail(int err, uint32_t now);
  bool syncNow();
  uint32_t now() { return clk_(clk_ctx_); }
  Sink& sink_; Ring& ring_; ClockMs clk_; void* clk_ctx_; HeaderFn hdr_; void* hdr_ctx_; WriterConfig c_;
  WriterStats st_;
  bool mounted_ = false, open_ = false, dirty_ = false;
  uint32_t retry_at_ = 0, last_sync_at_ = 0, synced_critical_ = 0;
  char name_[48] = {0};
};

struct SamplerConfig {
  uint32_t active_ms = 50;        // sample period while any output/run/tune/pending work is active
  uint32_t idle_ms = 1000;        // sample period while stopped and idle
  uint32_t status_ms = 2000;      // writer/ring health record period
  uint8_t pages_per_tick = 2;     // trace pages copied per tick after a Tune run ends (bounded lock use)
};

typedef void (*SampleHook)(uint32_t seq, uint32_t t, uint32_t run, bool active, void* ctx);

class Sampler {
 public:
  Sampler(App& app, Ring& ring, const WriterStats* ws, const SamplerConfig& c = SamplerConfig());
  void setHook(SampleHook h, void* ctx) { hook_ = h; hook_ctx_ = ctx; }
  void tick(uint32_t now);                  // call every few ms from the sampler task
  uint32_t critical() const { return critical_.load(std::memory_order_acquire); }
  // Published copies for other tasks (console status, writer receipt); updated at the end of every tick/mark.
  uint32_t seq() const { return pub_seq_.load(std::memory_order_relaxed); }
  uint32_t dropped() const { return pub_dropped_.load(std::memory_order_relaxed); }
  uint32_t runId() const { return pub_run_.load(std::memory_order_relaxed); }
  bool runActive() const { return active_; }
  void restart();                           // new logging session: fresh timers / run tracking; seq keeps counting
  // Session marker record (critical): k = 'O' on, 'Z' off. Returns false if dropped.
  bool mark(char k, uint32_t now, uint32_t session, const char* why);
 private:
  bool emit(char* buf, size_t n, bool critical);
  void publish();
  std::atomic<uint32_t> pub_seq_{0}, pub_dropped_{0}, pub_run_{0};
  void sample(uint32_t now);
  void status(uint32_t now);
  void traceStep(uint32_t now);
  App& app_; Ring& ring_; const WriterStats* ws_; SamplerConfig c_;
  SampleHook hook_ = nullptr; void* hook_ctx_ = nullptr;
  std::atomic<uint32_t> critical_{0};
  uint32_t seq_ = 0, dropped_ = 0, next_ = 0, next_status_ = 0, run_ = 0, run_t0_ = 0, runs_ = 0;
  bool started_ = false, active_ = false, run_tune_ = false;
  // last observed values (transition detection)
  uint8_t st_ = 0, flt_ = 0, ls_ = 0xFF, tph_ = 0; bool tob_ = false, tcb_ = false; uint32_t sr_ = 0, se_ = 0;
  float peak_ = 0;
  // trace dump state
  uint32_t trace_done_run_ = 0, trace_run_ = 0, trace_off_ = 0; int8_t trace_dir_ = -1;
  uint32_t trace_pending_from_ = 0;
};


// ---------------------------------------------------------------- runtime toggle (USB console)
// Phases. Transitions: Off -on()-> Starting -writer-> Running -off()-> Stopping -sampler(Z)-> Draining -writer-> Off.
// on() admission: fresh console line epoch, Stopped, detached, nothing pending, no output, no Tune running, no maintenance /
// OTA hold. It grants nothing else (no arm, no motion, no network). off() is accepted in any phase and never touches control.
enum Phase : uint8_t { kOff = 0, kStarting, kRunning, kStopping, kDraining };
const char* phaseName(uint8_t p);
enum OnResult : uint8_t { kOnOk = 0, kOnAlready, kOnBusy, kOnNotStopped, kOnStaleEpoch, kOnNoResources };
enum OffResult : uint8_t { kOffNotActive = 0, kOffRequested, kOffCancelledBeforeStart };
const char* onResultName(uint8_t r);

// Bounded, truthful end-of-session receipt (written by the writer task when the session reaches Off).
struct OffReceipt {
  uint32_t write_err = 0, sync_err = 0, open_fail = 0;   // in this session
  uint32_t session = 0, t_req = 0, t_done = 0, seq_last = 0, bytes = 0, synced = 0, dropped = 0, discarded = 0, close_err = 0;
  int32_t last_err = 0;
  uint8_t wstate = 0;
  bool z_written = false;   // the off marker reached the ring (it may still be lost if the card fails afterwards)
  bool complete = false;    // every produced byte up to Z was written AND synced, nothing discarded, close succeeded
};

class Platform {
 public:
  virtual ~Platform() {}
  // First enable only: provide ring memory (power-of-two bytes) and start the sampler/writer tasks. false = refuse on().
  virtual bool prepare(uint8_t** mem, uint32_t* cap) = 0;
};

class Controller {
 public:
  Controller(App& app, Sink& sink, Platform& plat, ClockMs clk, void* clk_ctx, HeaderFn hdr, void* hdr_ctx,
             const SamplerConfig& sc = SamplerConfig(), const WriterConfig& wc = WriterConfig(), uint32_t drain_ms = 3000);
  OnResult on(uint32_t line_epoch);   // console task
  OffResult off(uint32_t now);        // console task
  void samplerStep(uint32_t now);     // sampler task (every ~10 ms)
  void writerStep(uint32_t now);      // writer task (every ~10 ms)
  uint8_t phase() const { return ph_.load(); }
  uint32_t session() const { return session_.load(); }
  bool prepared() const { return prepared_; }
  bool lastReceipt(OffReceipt* out) const;   // false before the first session ended
  const WriterStats& stats() const { return w_.stats(); }
  const Ring& ring() const { return ring_; }
  const Sampler& sampler() const { return s_; }
  uint32_t onRefusals() const { return refused_.load(); }
  void setSampleHook(SampleHook h, void* ctx) { s_.setHook(h, ctx); }   // before the first on()
 private:
  App& app_; Platform& plat_;
  Ring ring_; Writer w_; Sampler s_;
  uint32_t drain_ms_;
  bool prepared_ = false;
  std::atomic<uint8_t> ph_{kOff};
  std::atomic<uint32_t> session_{0}, refused_{0}, t_off_req_{0};
  uint32_t s_session_ = 0, drain_t0_ = 0, base_bytes_ = 0, base_close_err_ = 0, base_drops_ = 0, base_werr_ = 0, base_serr_ = 0, base_operr_ = 0;
  bool draining_ = false;
  std::atomic<bool> z_ok_{false};
  // Double buffer: the writer fills the slot not currently published, then publishes its index (release).
  OffReceipt receipts_[2];
  std::atomic<int8_t> receipt_idx_{-1};
};


// Console reply for `sdlog [status|on|off]` (one JSON object, no newline). Called on the console task only.
struct NativeInfo { uint32_t boot = 0, boot_count = 0, file_index = 0; int32_t reset_reason = -1, sink_errno = 0, stack_free_s = -1, stack_free_w = -1; };
bool consoleCommand(Controller& c, int argc, char** argv, uint32_t line_epoch, uint32_t now, const NativeInfo* ni, char* out, size_t cap);

}  // namespace sdlog
}  // namespace pc
