#pragma once
// sd_bus.h -- private bench RFTEST: ONE owner at a time of the single SD card volume (/sd, VSPI) shared by the v0.1.50
// diagnostic logger (writer task) and the base-cached remote-firmware cache /pcfw (radio task). Portable; host-tested.
//
// Why a token and not SD.begin()/SD.end() alone (arduino-esp32 2.0.17 libraries/SD/src/SD.cpp): SDFS::begin() returns true
// at once when the volume is already mounted (_pdrv != 0xFF), whoever mounted it, and SDFS::end() unmounts and unregisters the
// VFS path under every file still open. Two independent owners could therefore unmount each other's open files.
//
// Rules:
//  * acquire(who): non-blocking. Reserve the owner under a short lock, mount OUTSIDE the lock (no task waits on a slow card
//    behind the lock), publish mounted. Another owner => kBusy, nothing touched. A failed mount gives the volume back (kNoCard).
//  * release(who, handles): only the current owner, and only with ZERO open file handles (the caller passes its real count);
//    otherwise refused and the volume stays mounted for that owner (never pulled from under an open file).
//  * The cache side (CacheLease) holds its lease across one cache job (Check remote step, transfer, registration check) and
//    ends it explicitly. It waits for a handoff only when the logger is known to be releasing (App OTA hold: the qualified v150
//    writer pauses = sync, close, unmount), bounded by kHandoffMs, and abandons the wait on STOP/cancel.
#include <stdint.h>
#include <atomic>

namespace sdbus {

enum Owner : uint8_t { kNone = 0, kLogger = 1, kCache = 2 };
enum Result : uint8_t { kOk = 0, kBusy, kNoCard };

class Volume {   // SDK seam: production = SPI3/VSPI + SD.begin/SD.end (sd_volume_native.h)
 public:
  virtual ~Volume() {}
  virtual bool mount() = 0;     // true = mounted with a card present
  virtual void unmount() = 0;
};
class Lock {     // short critical sections only (no I/O inside)
 public:
  virtual ~Lock() {}
  virtual void lock() = 0;
  virtual void unlock() = 0;
};

struct Stats {
  std::atomic<uint32_t> grants[3], busy[3], mount_fail[3], releases[3], release_refused[3];
  std::atomic<uint32_t> handoff_waits{0}, handoff_ok{0}, handoff_timeout{0}, handoff_cancel{0}, busy_refused{0};
  Stats() { for (int i = 0; i < 3; ++i) { grants[i] = 0; busy[i] = 0; mount_fail[i] = 0; releases[i] = 0; release_refused[i] = 0; } }
};

class Bus {
 public:
  Bus(Volume& v, Lock& l) : vol_(v), l_(l) {}
  Result acquire(Owner who) {
    if (who != kLogger && who != kCache) return kBusy;
    { G g(l_);
      if (owner_ == who) return mounted_ ? kOk : kNoCard;
      if (owner_ != kNone) { st_.busy[who].fetch_add(1); return kBusy; }
      owner_ = who; mounted_ = false; }
    const bool ok = vol_.mount();   // only the reserving owner gets here
    G g(l_);
    if (ok) { mounted_ = true; st_.grants[who].fetch_add(1); return kOk; }
    owner_ = kNone; st_.mount_fail[who].fetch_add(1);
    return kNoCard;
  }
  bool release(Owner who, uint32_t open_handles) {
    bool was_mounted;
    { G g(l_);
      if (owner_ != who || who == kNone) return false;
      if (open_handles) { st_.release_refused[who].fetch_add(1); return false; }
      was_mounted = mounted_; }
    if (was_mounted) vol_.unmount();   // owner-only path: nobody else can mount while owner_ == who
    G g(l_);
    mounted_ = false; owner_ = kNone; st_.releases[who].fetch_add(1);
    return true;
  }
  bool mountedBy(Owner who) const { G g(l_); return owner_ == who && mounted_; }
  Owner owner() const { G g(l_); return owner_; }
  const Stats& stats() const { return st_; }
  Stats& stats() { return st_; }
 private:
  struct G { Lock& l; explicit G(Lock& x) : l(x) { l.lock(); } ~G() { l.unlock(); } };
  Volume& vol_; Lock& l_;
  Owner owner_ = kNone; bool mounted_ = false;
  Stats st_;
};

// Radio-task side of the cache: one lease per cache job. enter() is called per SD operation (rfw::IoGate::enter).
class CacheLease {
 public:
  class Hooks {
   public:
    virtual ~Hooks() {}
    virtual bool handoffExpected() = 0;   // the logger is releasing now (App OTA hold active)
    virtual bool cancelled() = 0;         // STOP / UI cancel / boot verification: abandon a wait
    virtual void idle() = 0;              // between waits: task heartbeat + yield
    virtual uint32_t now() = 0;
  };
  static const uint32_t kHandoffMs = 5000;   // > the logger's worst pause (one sync + close) on a slow card
  CacheLease(Bus& b, Hooks& h) : bus_(b), h_(h) {}
  // true = the operation may run: either the volume is mounted for the cache, or this lease found no card (the Fs adapter
  // then reports present() == false and touches nothing). false = busy (logger owns it); no SD access happened.
  // ONE decision per job: after a refusal (busy, wait timeout or cancel) every later operation of the same job is refused at
  // once, without another acquire or wait, until end(); no card is likewise decided once (one mount attempt per job).
  bool enter() {
    if (nocard_) return true;
    if (refused_) return false;
    uint32_t t0 = 0; bool waiting = false;
    for (;;) {
      const Result r = bus_.acquire(kCache);
      if (r == kOk) { if (waiting) bus_.stats().handoff_ok.fetch_add(1); return true; }
      if (r == kNoCard) { nocard_ = true; return true; }
      if (!h_.handoffExpected()) { bus_.stats().busy_refused.fetch_add(1); refused_ = true; return false; }
      if (!waiting) { waiting = true; t0 = h_.now(); bus_.stats().handoff_waits.fetch_add(1); }
      if (h_.cancelled()) { bus_.stats().handoff_cancel.fetch_add(1); refused_ = true; return false; }
      if (uint32_t(h_.now() - t0) >= kHandoffMs) { bus_.stats().handoff_timeout.fetch_add(1); refused_ = true; return false; }
      h_.idle();
    }
  }
  // End of a cache job (and every failure / STOP exit). false = refused because a cache file is still open: kept mounted.
  bool end(uint32_t open_handles) {
    nocard_ = false; refused_ = false;
    if (bus_.owner() != kCache) return true;
    return bus_.release(kCache, open_handles);
  }
  bool mounted() const { return bus_.mountedBy(kCache); }
 private:
  Bus& bus_; Hooks& h_;
  bool nocard_ = false, refused_ = false;   // radio task only; reset by end()
};

}  // namespace sdbus
