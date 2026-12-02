#pragma once
// sd_cache_fs.h -- private bench RFTEST: the remote-firmware cache's (/pcfw) card adapter and its IO gate.
// The file operations are the bench main's proven non-minimal SdFs (remote-c3-port main-bench-src/src/main.cpp, !PC_CORE_MINIMAL
// branch) unchanged in behaviour, with two differences: the card is present only while the cache holds the SD bus lease, and
// every File opened here is counted and closed inside the same call (open_handles() is the real count the release checks).
// Program storage is NOT given this adapter: ProgramStore keeps the core-minimal stub (setSdPresent(false), unchanged).
// Runs on the radio task only (rfw::RemoteCache owner); never on the control, UI, console or logger tasks.
#include <SD.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <atomic>
#include "pc_fs.h"
#include "pc_rfw_cache.h"
#include "sd_bus.h"

namespace sdbus {

class CacheFs : public pc::Fs {
 public:
  CacheFs(Bus& bus, const char* mount_path) : bus_(bus), mount_(mount_path) {}
  uint32_t openHandles() const { return open_.load(); }
  bool present() override { return bus_.mountedBy(kCache) && SD.cardType() != CARD_NONE; }
  bool exists(const char* p) override { return present() && SD.exists(p); }
  pc::FsState probe(const char* p, uint32_t* bytes = nullptr) override {
    if (bytes) *bytes = 0;
    const int saved = errno;
    auto done = [saved](pc::FsState state) { errno = saved; return state; };
    // Flat /pcfw namespace only, bound to the SAME explicit VFS mount SD.begin used, not cwd.
    if (!present() || !p || strncmp(p, "/pcfw/", 6) || !p[6] || strchr(p + 6, '/') || strchr(p + 6, '\\') || strstr(p + 6, "..")) return done(pc::FsState::Unknown);
    char full[160]; const int n = snprintf(full, sizeof full, "%s%s", mount_, p);
    if (n < 0 || size_t(n) >= sizeof full) return done(pc::FsState::Unknown);
    struct stat root, st; errno = 0;
    if (::stat(mount_, &root) != 0 || !S_ISDIR(root.st_mode)) return done(pc::FsState::Unknown);
    errno = 0; const int rc = ::stat(full, &st), error = errno;
    if (!rc) {
      if (!S_ISREG(st.st_mode) || uint64_t(st.st_size) > UINT32_MAX) return done(pc::FsState::Unknown);
      if (bytes) *bytes = uint32_t(st.st_size);
      return done(pc::FsState::Present);
    }
    // IDF 4.4.7 FatFS stat maps DISK_ERR/NOT_READY to EIO/ENODEV; VFS returns ENOENT for a missing mount: recheck the root.
    if (error != ENOENT) return done(pc::FsState::Unknown);
    errno = 0;
    return done(::stat(mount_, &root) == 0 && S_ISDIR(root.st_mode) ? pc::FsState::Absent : pc::FsState::Unknown);
  }
  bool readAll(const char* p, uint8_t* b, size_t cap, size_t* len) override {
    *len = 0;
    if (!present()) return false;
    H f(*this, SD.open(p, FILE_READ));
    if (!f || f.f.isDirectory()) return false;
    const size_t n = f.f.size();
    if (n > cap) return false;
    const size_t r = f.f.read(b, n);
    *len = r;
    return r == n;
  }
  bool writeAll(const char* p, const uint8_t* b, size_t n) override {
    if (!present()) return false;
    H f(*this, SD.open(p, "w"));
    if (!f) return false;
    const size_t w = f.f.write(b, n);
    f.f.flush();
    return w == n && !f.f.getWriteError();
  }
  bool append(const char* p, const uint8_t* b, size_t n) override {
    if (!present()) return false;
    H f(*this, SD.open(p, FILE_APPEND));
    if (!f || f.f.isDirectory()) return false;
    const size_t w = f.f.write(b, n);
    f.f.flush();
    return w == n && !f.f.getWriteError();
  }
  bool readAt(const char* p, uint32_t off, uint8_t* b, size_t n) override {
    if (!present()) return false;
    H f(*this, SD.open(p, FILE_READ));
    if (!f || f.f.isDirectory()) return false;
    const bool ok = uint64_t(off) + n <= uint64_t(f.f.size()) && f.f.seek(off);
    const size_t r = ok ? f.f.read(b, n) : 0;
    return ok && r == n;
  }
  bool size(const char* p, uint32_t* out) override {
    if (out) *out = 0;
    if (!present()) return false;
    H f(*this, SD.open(p, FILE_READ));
    if (!f || f.f.isDirectory()) return false;
    if (out) *out = uint32_t(f.f.size());
    return true;
  }
  bool rename(const char* a, const char* b) override { return present() && SD.rename(a, b); }
  bool remove(const char* p) override { return present() && (!SD.exists(p) || SD.remove(p)); }
  bool mkdir(const char* p) override { return present() && (SD.exists(p) || SD.mkdir(p)); }
  uint64_t freeBytes() override { return present() ? SD.totalBytes() - SD.usedBytes() : 0; }
  int list(const char*, int, pc::FsEntry*, int, int* total) override { if (total) *total = 0; return -1; }   // not used by /pcfw
 private:
  struct H {   // one counted File: closed (and uncounted) when the call returns, on every path
    CacheFs& o; File f;
    H(CacheFs& owner, File x) : o(owner), f(x) { if (f) o.open_.fetch_add(1); }
    ~H() { if (f) { f.close(); o.open_.fetch_sub(1); } }
    explicit operator bool() const { return (bool)f; }
  };
  Bus& bus_; const char* mount_;
  std::atomic<uint32_t> open_{0};
};

// rfw::IoGate of the cache: the App's program-file IO gate (unchanged) + the SD bus lease. exit() keeps the lease (one mount
// per cache job, not per 512-byte section); the job owner ends it with endJob().
class CacheGate : public rfw::IoGate {
 public:
  class AppIo {
   public:
    virtual ~AppIo() {}
    virtual bool ioEnter() = 0;
    virtual void ioExit() = 0;
    virtual void beat() = 0;   // per-chunk heartbeat/yield (unchanged SdGate::idle)
  };
  CacheGate(AppIo& app, CacheLease& lease, CacheFs& fs) : app_(app), lease_(lease), fs_(fs) {}
  // Lease FIRST: a bounded handoff wait never holds the App's io_busy_ (which refuses Start/settings while set). Then the
  // unchanged App IO gate for exactly one SD operation. A refused IO gate keeps the lease (ended with the job).
  bool enter() override {
    if (!lease_.enter()) return false;
    return app_.ioEnter();
  }
  void exit() override { app_.ioExit(); }
  void idle() override { app_.beat(); }
  bool endJob() { return lease_.end(fs_.openHandles()); }
 private:
  AppIo& app_; CacheLease& lease_; CacheFs& fs_;
};

}  // namespace sdbus
