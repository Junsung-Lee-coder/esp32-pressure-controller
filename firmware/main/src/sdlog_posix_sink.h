#pragma once
// SD diagnostic log: POSIX sink over an already mounted FatFs VFS directory (target: "/sd/PCLOG"). Host-testable on a real
// POSIX filesystem. Create-only: O_CREAT|O_EXCL (IDF 4.4.7 vfs_fat maps it to FA_CREATE_NEW); never truncates,
// renames, deletes or reopens an existing file; a name collision just moves to the next index.
#include <atomic>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "pc_sdlog.h"

namespace sdlognative {

class PosixSink : public pc::sdlog::Sink {
 public:
  typedef bool (*MountFn)(void* ctx);
  typedef void (*UnmountFn)(void* ctx);
  PosixSink(const char* dir, MountFn m, UnmountFn u, void* ctx) : dir_(dir), m_(m), u_(u), ctx_(ctx) {}
  std::atomic<uint32_t> last_index{0};
  std::atomic<int32_t> last_errno{0};
  uint32_t openHandles() const { return fd_ >= 0 ? 1u : 0u; }   // RFTEST: the SD bus refuses an unmount with an open file

  bool mount() override {
    if (m_ && !m_(ctx_)) return false;
    // From here the volume is mounted: every refusal below releases it again (the Writer only unmounts after success).
    struct stat st;
    if (::stat(dir_, &st) == 0) {
      if (S_ISDIR(st.st_mode)) return true;
      last_errno.store(ENOTDIR);
      unmount();
      return false;
    }
    if (errno != ENOENT) { last_errno.store(errno); unmount(); return false; }
    if (::mkdir(dir_, 0775) == 0) return true;
    last_errno.store(errno);
    unmount();
    return false;
  }
  void unmount() override { if (u_) u_(ctx_); }
  bool openNew(char* name, size_t cap) override {
    if (fd_ >= 0) return false;
    uint32_t hi = 0;
    DIR* d = ::opendir(dir_);
    if (!d) { last_errno.store(errno); return false; }
    for (int guard = 0; guard < 20000; ++guard) {
      struct dirent* e = ::readdir(d);
      if (!e) break;
      unsigned v = 0;
      char tail[8] = {0};
      if ((e->d_name[0] == 'L' || e->d_name[0] == 'l') && sscanf(e->d_name + 1, "%5u.%3s", &v, tail) == 2 && v > hi) hi = v;
    }
    ::closedir(d);
    for (uint32_t i = hi + 1, tries = 0; tries < 16 && i <= 99999; ++i, ++tries) {
      if (createIndex(i, name, cap)) return true;
      if (last_errno.load() != EEXIST) return false;
    }
    return false;
  }
  // Exclusive create of L<i>.LOG. An existing name (EEXIST) is never opened, truncated or modified.
  bool createIndex(uint32_t i, char* name, size_t cap) {
    if (fd_ >= 0) return false;
    char path[256];
    const int n = snprintf(path, sizeof path, "%s/L%05u.LOG", dir_, (unsigned)i);
    if (n <= 0 || (size_t)n >= sizeof path) { last_errno.store(ENAMETOOLONG); return false; }
    const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0664);
    if (fd < 0) { last_errno.store(errno); return false; }
    fd_ = fd;
    last_index.store(i);
    snprintf(name, cap, "L%05u.LOG", (unsigned)i);
    return true;
  }
  int32_t write(const uint8_t* p, uint32_t n) override {
    if (fd_ < 0) return -EBADF;
    const ssize_t w = ::write(fd_, p, n);
    if (w < 0) { last_errno.store(errno); return -(int32_t)errno; }
    return (int32_t)w;
  }
  int sync() override {
    if (fd_ < 0) return -EBADF;
    if (::fsync(fd_) == 0) return 0;
    last_errno.store(errno);
    return -errno;
  }
  int close() override {
    if (fd_ < 0) return 0;
    const int r = ::close(fd_);
    fd_ = -1;
    if (r == 0) return 0;
    last_errno.store(errno);
    return -errno;
  }

 private:
  const char* dir_;
  MountFn m_;
  UnmountFn u_;
  void* ctx_;
  int fd_ = -1;
};

}  // namespace sdlognative
