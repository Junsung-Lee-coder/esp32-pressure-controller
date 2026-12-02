// pc_fs_host.cpp -- MemFs / HostDirFs / MemKv (호스트 전용).
#include "pc_fs_host.h"

#if !defined(ARDUINO) && !defined(ESP_PLATFORM)

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>
#include <algorithm>
#include <stdio.h>

namespace pc {

namespace {

const size_t kHalf = (size_t)-1;   // 고장 파라미터: "쓰기 길이의 절반"

void fillEntry(FsEntry* e, const std::string& name, bool is_dir, uint64_t size) {
  memset(e->name, 0, sizeof e->name);
  memcpy(e->name, name.data(), name.size());
  e->is_dir = is_dir;
  e->size = (uint32_t)size;
}

bool nameFits(const std::string& n) { return n.size() < sizeof(FsEntry::name); }

uint32_t fnv(const std::vector<uint8_t>& d) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < d.size(); i++) { h ^= d[i]; h *= 16777619u; }
  return h;
}

}  // namespace

// ===================================================================== MemFs
MemFs::MemFs()
    : present_(true), capacity_(4ull << 30), rename_mode_(RenameMode::Replace), total_(0),
      cut_armed_(false), cut_fired_(false), cut_after_(0) {
  for (int i = 0; i < kFsOpCount; i++) counts_[i] = 0;
}

bool MemFs::normalize(const char* path, std::string* out) {
  if (!path || path[0] != '/') return false;
  std::string r;
  const char* p = path;
  while (*p) {
    while (*p == '/') p++;
    if (!*p) break;
    const char* s = p;
    while (*p && *p != '/') p++;
    const std::string comp(s, (size_t)(p - s));
    if (comp == "." || comp == "..") return false;
    r += "/";
    r += comp;
  }
  if (r.empty()) r = "/";
  *out = r;
  return true;
}

bool MemFs::isDir(const std::string& p) const {
  if (p == "/") return true;
  std::map<std::string, Node>::const_iterator it = nodes_.find(p);
  return it != nodes_.end() && it->second.dir;
}

uint64_t MemFs::used() const {
  uint64_t u = 0;
  for (std::map<std::string, Node>::const_iterator it = nodes_.begin(); it != nodes_.end(); ++it) {
    if (!it->second.dir) u += it->second.data.size();
  }
  return u;
}
uint64_t MemFs::usedBytes() const { return used(); }

MemFs::Hit MemFs::tick(FsOp op, size_t write_len) {
  Hit h;
  h.kind = Kind::Fail;
  h.param = 0;
  h.fired = false;
  counts_[(int)op]++;
  total_++;
  if (cut_armed_ && total_ > cut_after_) {
    cut_armed_ = false;
    cut_fired_ = true;
    h.kind = Kind::Eject;
    h.param = write_len / 2;
    h.fired = true;
    return h;
  }
  for (size_t i = 0; i < rules_.size();) {
    Rule& r = rules_[i];
    if (r.op == op && --r.remaining == 0) {
      if (!h.fired) {
        h.kind = r.kind;
        h.param = (r.param == kHalf) ? write_len / 2 : r.param;
        h.fired = true;
      }
      rules_.erase(rules_.begin() + (long)i);
    } else {
      i++;
    }
  }
  return h;
}

void MemFs::failNth(FsOp op, int nth) { Rule r = {op, nth, Kind::Fail, 0}; rules_.push_back(r); }
void MemFs::shortWriteNth(int nth, size_t keep) { Rule r = {FsOp::Write, nth, Kind::Short, keep}; rules_.push_back(r); }
void MemFs::garbleWriteNth(int nth, size_t idx) { Rule r = {FsOp::Write, nth, Kind::Garble, idx}; rules_.push_back(r); }
void MemFs::ejectNth(FsOp op, int nth) { Rule r = {op, nth, Kind::Eject, kHalf}; rules_.push_back(r); }
void MemFs::cutAfter(int n_ops) {
  cut_armed_ = true;
  cut_fired_ = false;
  cut_after_ = total_ + n_ops;
}
void MemFs::clearFaults() {
  rules_.clear();
  cut_armed_ = false;
}
void MemFs::resetCounters() {
  for (int i = 0; i < kFsOpCount; i++) counts_[i] = 0;
  total_ = 0;
  cut_after_ = 0;
}

bool MemFs::present() { return present_; }

bool MemFs::exists(const char* path) {
  Hit h = tick(FsOp::Exists, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p)) return false;
  return p == "/" || nodes_.find(p) != nodes_.end();
}

FsState MemFs::probe(const char* path, uint32_t* bytes) {
  if (bytes) *bytes = 0;
  Hit h = tick(FsOp::Exists, 0);
  if (!present_ || h.fired) {
    if (h.fired && h.kind == Kind::Eject) present_ = false;
    return FsState::Unknown;
  }
  std::string p;
  if (!normalize(path, &p)) return FsState::Unknown;
  auto it = nodes_.find(p);
  if (it == nodes_.end()) return FsState::Absent;
  if (it->second.dir || it->second.data.size() > UINT32_MAX) return FsState::Unknown;
  if (bytes) *bytes = uint32_t(it->second.data.size());
  return FsState::Present;
}

bool MemFs::readAll(const char* path, uint8_t* buf, size_t cap, size_t* len) {
  Hit h = tick(FsOp::Read, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p)) return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it == nodes_.end() || it->second.dir) return false;
  if (it->second.data.size() > cap) return false;
  if (!it->second.data.empty()) memcpy(buf, &it->second.data[0], it->second.data.size());
  if (len) *len = it->second.data.size();
  return true;
}

bool MemFs::writeAll(const char* path, const uint8_t* buf, size_t len) {
  Hit h = tick(FsOp::Write, len);
  if (!present_) return false;
  if (h.fired && h.kind == Kind::Fail) return false;
  std::string p;
  if (!normalize(path, &p) || p == "/") return false;
  const std::string parent = p.substr(0, p.rfind('/'));
  if (!isDir(parent.empty() ? std::string("/") : parent)) return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it != nodes_.end() && it->second.dir) return false;

  size_t n = len;
  bool ok = true;
  if (h.fired && (h.kind == Kind::Short || h.kind == Kind::Eject)) {
    if (h.param < n) n = h.param;
    ok = false;
  }
  const uint64_t existing = (it != nodes_.end()) ? it->second.data.size() : 0;
  const uint64_t u = used() - existing;                     // 덮어쓰기 대상의 기존 용량은 반환
  const uint64_t avail = capacity_ > u ? capacity_ - u : 0;
  if ((uint64_t)n > avail) {                                 // 카드 가득: 들어가는 만큼만 저장하고 실패 (실제 FS 동작)
    n = (size_t)avail;
    ok = false;
  }
  Node& nd = nodes_[p];
  nd.dir = false;
  nd.data.assign(buf, buf + n);
  if (h.fired && h.kind == Kind::Garble && n == len && len > 0) {
    nd.data[h.param < len ? h.param : len - 1] ^= 0x5A;
  }
  if (h.fired && h.kind == Kind::Eject) present_ = false;
  return ok;
}

bool MemFs::append(const char* path, const uint8_t* buf, size_t len) {
  Hit h = tick(FsOp::Write, len);
  if (!present_) return false;
  if (h.fired && h.kind == Kind::Fail) return false;
  std::string p;
  if (!normalize(path, &p) || p == "/") return false;
  const std::string parent = p.substr(0, p.rfind('/'));
  if (!isDir(parent.empty() ? std::string("/") : parent)) return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it != nodes_.end() && it->second.dir) return false;
  size_t n = len;
  bool ok = true;
  if (h.fired && (h.kind == Kind::Short || h.kind == Kind::Eject)) {
    if (h.param < n) n = h.param;
    ok = false;
  }
  const uint64_t u = used();
  const uint64_t avail = capacity_ > u ? capacity_ - u : 0;
  if ((uint64_t)n > avail) { n = (size_t)avail; ok = false; }
  Node& nd = nodes_[p];
  nd.dir = false;
  const size_t at = nd.data.size();
  if (n) nd.data.insert(nd.data.end(), buf, buf + n);
  if (h.fired && h.kind == Kind::Garble && n == len && len > 0) nd.data[at + (h.param < len ? h.param : len - 1)] ^= 0x5A;
  if (h.fired && h.kind == Kind::Eject) present_ = false;
  return ok;
}

bool MemFs::readAt(const char* path, uint32_t off, uint8_t* buf, size_t len) {
  Hit h = tick(FsOp::Read, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p)) return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it == nodes_.end() || it->second.dir) return false;
  if ((uint64_t)off + len > it->second.data.size()) return false;
  if (len) memcpy(buf, &it->second.data[off], len);
  return true;
}

bool MemFs::size(const char* path, uint32_t* out) {
  if (out) *out = 0;
  Hit h = tick(FsOp::Exists, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p)) return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it == nodes_.end() || it->second.dir || it->second.data.size() > 0xFFFFFFFFull) return false;
  if (out) *out = (uint32_t)it->second.data.size();
  return true;
}

bool MemFs::rename(const char* from, const char* to) {
  Hit h = tick(FsOp::Rename, 0);
  if (!present_) return false;
  std::string a, b;
  const bool pathsOk = normalize(from, &a) && normalize(to, &b) && a != "/" && b != "/";
  const bool fail = h.fired;       // Fail 또는 Eject
  if (fail) {
    // 비원자적 교체 모델: 고장 시점에 대상이 이미 사라져 있다.
    if (pathsOk && rename_mode_ == RenameMode::ReplaceNonAtomic) {
      std::map<std::string, Node>::iterator ft = nodes_.find(a), tt = nodes_.find(b);
      if (ft != nodes_.end() && !ft->second.dir && tt != nodes_.end() && !tt->second.dir && a != b) nodes_.erase(tt);
    }
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  if (!pathsOk) return false;
  std::map<std::string, Node>::iterator f = nodes_.find(a);
  if (f == nodes_.end() || f->second.dir) return false;
  if (a == b) return true;
  const std::string parent = b.substr(0, b.rfind('/'));
  if (!isDir(parent.empty() ? std::string("/") : parent)) return false;
  std::map<std::string, Node>::iterator t = nodes_.find(b);
  if (t != nodes_.end()) {
    if (t->second.dir) return false;
    if (rename_mode_ == RenameMode::FailIfExists) return false;
  }
  Node moved = f->second;
  nodes_.erase(f);
  nodes_[b] = moved;
  return true;
}

bool MemFs::remove(const char* path) {
  Hit h = tick(FsOp::Remove, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p) || p == "/") return false;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it == nodes_.end()) return false;
  if (it->second.dir) {                                       // 빈 폴더만
    std::map<std::string, Node>::iterator nx = it;
    ++nx;
    if (nx != nodes_.end() && nx->first.compare(0, p.size() + 1, p + "/") == 0) return false;
  }
  nodes_.erase(it);
  return true;
}

bool MemFs::mkdir(const char* path) {
  Hit h = tick(FsOp::Mkdir, 0);
  if (!present_) return false;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return false;
  }
  std::string p;
  if (!normalize(path, &p)) return false;
  if (p == "/") return true;
  std::map<std::string, Node>::iterator it = nodes_.find(p);
  if (it != nodes_.end()) return it->second.dir;
  const std::string parent = p.substr(0, p.rfind('/'));
  if (!isDir(parent.empty() ? std::string("/") : parent)) return false;
  Node nd;
  nd.dir = true;
  nodes_[p] = nd;
  return true;
}

int MemFs::list(const char* dir, int offset, FsEntry* out, int max, int* total) {
  Hit h = tick(FsOp::List, 0);
  if (total) *total = 0;
  if (!present_) return -1;
  if (h.fired) {
    if (h.kind == Kind::Eject) present_ = false;
    return -1;
  }
  std::string d;
  if (!normalize(dir, &d)) return 0;
  if (!isDir(d)) return 0;
  const std::string prefix = (d == "/") ? std::string("/") : d + "/";
  int idx = 0, filled = 0;
  for (std::map<std::string, Node>::const_iterator it = nodes_.lower_bound(prefix); it != nodes_.end(); ++it) {
    if (it->first.compare(0, prefix.size(), prefix) != 0) break;
    const std::string rest = it->first.substr(prefix.size());
    if (rest.empty() || rest.find('/') != std::string::npos) continue;   // 직속 자식만
    if (!nameFits(rest)) continue;                                        // FsEntry 에 못 담는 이름은 제외
    if (idx >= offset && filled < max && out) fillEntry(&out[filled++], rest, it->second.dir, it->second.data.size());
    idx++;
  }
  if (total) *total = idx;
  return filled;
}

uint64_t MemFs::freeBytes() {
  if (!present_) return 0;
  const uint64_t u = used();
  return capacity_ > u ? capacity_ - u : 0;
}

bool MemFs::put(const char* path, const uint8_t* data, size_t len) {
  std::string p;
  if (!normalize(path, &p) || p == "/") return false;
  for (size_t i = 1; i < p.size(); i++) {
    if (p[i] == '/') {
      Node d;
      d.dir = true;
      std::string sub = p.substr(0, i);
      if (nodes_.find(sub) == nodes_.end()) nodes_[sub] = d;
    }
  }
  Node nd;
  nd.dir = false;
  nd.data.assign(data, data + len);
  nodes_[p] = nd;
  return true;
}
bool MemFs::putString(const char* path, const std::string& s) {
  return put(path, reinterpret_cast<const uint8_t*>(s.data()), s.size());
}
bool MemFs::get(const char* path, std::vector<uint8_t>* out) const {
  std::string p;
  if (!normalize(path, &p)) return false;
  std::map<std::string, Node>::const_iterator it = nodes_.find(p);
  if (it == nodes_.end() || it->second.dir) return false;
  if (out) *out = it->second.data;
  return true;
}
bool MemFs::hasFile(const char* path) const {
  std::string p;
  if (!normalize(path, &p)) return false;
  std::map<std::string, Node>::const_iterator it = nodes_.find(p);
  return it != nodes_.end() && !it->second.dir;
}
bool MemFs::hasDir(const char* path) const {
  std::string p;
  return normalize(path, &p) && isDir(p);
}
std::string MemFs::dump() const {
  std::string s;
  char line[96];
  for (std::map<std::string, Node>::const_iterator it = nodes_.begin(); it != nodes_.end(); ++it) {
    if (it->second.dir) {
      s += "D " + it->first + "\n";
    } else {
      snprintf(line, sizeof line, " %u %08x\n", (unsigned)it->second.data.size(), (unsigned)fnv(it->second.data));
      s += "F " + it->first + line;
    }
  }
  return s;
}
int MemFs::fileCount(const char* dir) const {
  std::string d;
  if (!normalize(dir, &d)) return 0;
  const std::string prefix = (d == "/") ? std::string("/") : d + "/";
  int n = 0;
  for (std::map<std::string, Node>::const_iterator it = nodes_.lower_bound(prefix); it != nodes_.end(); ++it) {
    if (it->first.compare(0, prefix.size(), prefix) != 0) break;
    const std::string rest = it->first.substr(prefix.size());
    if (!rest.empty() && rest.find('/') == std::string::npos && !it->second.dir) n++;
  }
  return n;
}

// ================================================================== HostDirFs
bool HostDirFs::map(const char* path, std::string* real) const {
  if (!path || path[0] != '/' || root_.empty()) return false;
  const char* p = path;
  while (*p) {
    while (*p == '/') p++;
    const char* s = p;
    while (*p && *p != '/') p++;
    const size_t n = (size_t)(p - s);
    if ((n == 1 && s[0] == '.') || (n == 2 && s[0] == '.' && s[1] == '.')) return false;
  }
  *real = root_ + path;
  return true;
}

bool HostDirFs::present() {
  struct stat st;
  return !root_.empty() && ::stat(root_.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

bool HostDirFs::exists(const char* path) {
  std::string r;
  struct stat st;
  return present() && map(path, &r) && ::stat(r.c_str(), &st) == 0;
}

FsState HostDirFs::probe(const char* path, uint32_t* bytes) {
  if (bytes) *bytes = 0;
  const int saved = errno;
  auto done = [saved](FsState state) { errno = saved; return state; };
  std::string r; struct stat st;
  if (!present() || !map(path, &r)) return done(FsState::Unknown);
  errno = 0;
  const int rc = ::stat(r.c_str(), &st), error = errno;
  if (!rc) {
    if (!S_ISREG(st.st_mode) || uint64_t(st.st_size) > UINT32_MAX) return done(FsState::Unknown);
    if (bytes) *bytes = uint32_t(st.st_size);
    return done(FsState::Present);
  }
  // ENOENT may also mean that the mounted root disappeared.
  return done(error == ENOENT && present() ? FsState::Absent : FsState::Unknown);
}

bool HostDirFs::readAll(const char* path, uint8_t* buf, size_t cap, size_t* len) {
  std::string r;
  if (!present() || !map(path, &r)) return false;
  const int fd = ::open(r.c_str(), O_RDONLY);
  if (fd < 0) return false;
  struct stat st;
  bool ok = ::fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && (uint64_t)st.st_size <= cap;
  size_t got = 0;
  while (ok && got < (size_t)st.st_size) {
    const ssize_t k = ::read(fd, buf + got, (size_t)st.st_size - got);
    if (k <= 0) ok = false;
    else got += (size_t)k;
  }
  ::close(fd);
  if (ok && len) *len = got;
  return ok;
}

bool HostDirFs::append(const char* path, const uint8_t* buf, size_t len) {
  std::string r;
  if (!present() || !map(path, &r)) return false;
  const int fd = ::open(r.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd < 0) return false;
  bool ok = true;
  size_t put = 0;
  while (ok && put < len) {
    const ssize_t k = ::write(fd, buf + put, len - put);
    if (k <= 0) ok = false;
    else put += (size_t)k;
  }
  if (::close(fd) != 0) ok = false;
  return ok;
}

bool HostDirFs::readAt(const char* path, uint32_t off, uint8_t* buf, size_t len) {
  std::string r;
  if (!present() || !map(path, &r)) return false;
  const int fd = ::open(r.c_str(), O_RDONLY);
  if (fd < 0) return false;
  bool ok = ::lseek(fd, (off_t)off, SEEK_SET) == (off_t)off;
  size_t got = 0;
  while (ok && got < len) {
    const ssize_t k = ::read(fd, buf + got, len - got);
    if (k <= 0) ok = false;
    else got += (size_t)k;
  }
  ::close(fd);
  return ok;
}

bool HostDirFs::size(const char* path, uint32_t* out) {
  if (out) *out = 0;
  std::string r;
  struct stat st;
  if (!present() || !map(path, &r) || ::stat(r.c_str(), &st) != 0 || !S_ISREG(st.st_mode) || (uint64_t)st.st_size > 0xFFFFFFFFull) return false;
  if (out) *out = (uint32_t)st.st_size;
  return true;
}

bool HostDirFs::writeAll(const char* path, const uint8_t* buf, size_t len) {
  std::string r;
  if (!present() || !map(path, &r)) return false;
  const int fd = ::open(r.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0) return false;
  bool ok = true;
  size_t put = 0;
  while (ok && put < len) {
    const ssize_t k = ::write(fd, buf + put, len - put);
    if (k <= 0) ok = false;
    else put += (size_t)k;
  }
  if (ok && ::fsync(fd) != 0) ok = false;
  if (::close(fd) != 0) ok = false;
  return ok;
}

bool HostDirFs::rename(const char* from, const char* to) {
  std::string a, b;
  if (!present() || !map(from, &a) || !map(to, &b)) return false;
  return ::rename(a.c_str(), b.c_str()) == 0;
}

bool HostDirFs::remove(const char* path) {
  std::string r;
  struct stat st;
  if (!present() || !map(path, &r) || ::stat(r.c_str(), &st) != 0) return false;
  return S_ISDIR(st.st_mode) ? ::rmdir(r.c_str()) == 0 : ::unlink(r.c_str()) == 0;
}

bool HostDirFs::mkdir(const char* path) {
  std::string r;
  if (!present() || !map(path, &r)) return false;
  if (::mkdir(r.c_str(), 0755) == 0) return true;
  struct stat st;
  return errno == EEXIST && ::stat(r.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

int HostDirFs::list(const char* dir, int offset, FsEntry* out, int max, int* total) {
  if (total) *total = 0;
  if (!present()) return -1;
  std::string r;
  if (!map(dir, &r)) return 0;
  DIR* d = ::opendir(r.c_str());
  if (!d) return 0;
  std::vector<std::string> names;
  while (struct dirent* e = ::readdir(d)) {
    const std::string n = e->d_name;
    if (n == "." || n == ".." || !nameFits(n)) continue;
    names.push_back(n);
  }
  ::closedir(d);
  std::sort(names.begin(), names.end());
  if (total) *total = (int)names.size();
  int filled = 0;
  for (int i = offset < 0 ? 0 : offset; i < (int)names.size() && filled < max && out; i++) {
    struct stat st;
    const std::string full = r + "/" + names[(size_t)i];
    if (::stat(full.c_str(), &st) != 0) continue;
    fillEntry(&out[filled++], names[(size_t)i], S_ISDIR(st.st_mode), S_ISDIR(st.st_mode) ? 0 : (uint64_t)st.st_size);
  }
  return filled;
}

uint64_t HostDirFs::freeBytes() {
  struct statvfs sv;
  if (!present() || ::statvfs(root_.c_str(), &sv) != 0) return 0;
  return (uint64_t)sv.f_bavail * (uint64_t)sv.f_frsize;
}

// ===================================================================== MemKv
MemKv::MemKv() : writes_(0), reads_(0), erases_(0), total_(0), cut_armed_(false), cut_fired_(false), dead_(false), cut_after_(0) {}

MemKv::Hit MemKv::tick(Op op) {
  Hit h;
  h.fired = false;
  h.kind = Kind::Fail;
  h.param = 0;
  total_++;
  if (op == Op::Read) reads_++;
  else if (op == Op::Write) writes_++;
  else erases_++;
  if (cut_armed_ && total_ > cut_after_) {
    cut_armed_ = false;
    cut_fired_ = true;
    dead_ = true;
    h.fired = true;
    h.kind = Kind::Tear;
    h.param = kHalf;
    return h;
  }
  for (size_t i = 0; i < rules_.size();) {
    Rule& r = rules_[i];
    if (r.op == op && --r.remaining == 0) {
      if (!h.fired) {
        h.fired = true;
        h.kind = r.kind;
        h.param = r.param;
      }
      rules_.erase(rules_.begin() + (long)i);
    } else {
      i++;
    }
  }
  return h;
}

void MemKv::failWriteNth(int n) { Rule r = {Op::Write, n, Kind::Fail, 0}; rules_.push_back(r); }
void MemKv::tearWriteNth(int n, size_t keep) { Rule r = {Op::Write, n, Kind::Tear, keep}; rules_.push_back(r); }
void MemKv::garbleWriteNth(int n, size_t idx) { Rule r = {Op::Write, n, Kind::Garble, idx}; rules_.push_back(r); }
void MemKv::failReadNth(int n) { Rule r = {Op::Read, n, Kind::Fail, 0}; rules_.push_back(r); }
void MemKv::failEraseNth(int n) { Rule r = {Op::Erase, n, Kind::Fail, 0}; rules_.push_back(r); }
void MemKv::cutAfter(int n_ops) {
  cut_armed_ = true;
  cut_fired_ = false;
  cut_after_ = total_ + n_ops;
}
void MemKv::clearFaults() {
  rules_.clear();
  cut_armed_ = false;
}

bool MemKv::read(const char* key, uint8_t* buf, size_t cap, size_t* len) {
  Hit h = tick(Op::Read);
  if (dead_ || h.fired) return false;
  std::map<std::string, std::vector<uint8_t> >::iterator it = data_.find(key);
  if (it == data_.end()) { if(len)*len=0; return false; }
  if (it->second.size() > cap) { if(len)*len=it->second.size(); return false; }
  if (!it->second.empty()) memcpy(buf, &it->second[0], it->second.size());
  if (len) *len = it->second.size();
  return true;
}

bool MemKv::write(const char* key, const uint8_t* buf, size_t len) {
  Hit h = tick(Op::Write);
  if (dead_ && !h.fired) return false;
  if (h.fired && h.kind == Kind::Fail) return false;
  if (h.fired && h.kind == Kind::Tear) {
    size_t keep = (h.param == kHalf) ? len / 2 : (h.param < len ? h.param : len);
    data_[key].assign(buf, buf + keep);
    return false;
  }
  data_[key].assign(buf, buf + len);
  if (h.fired && h.kind == Kind::Garble && len > 0) data_[key][h.param < len ? h.param : len - 1] ^= 0x5A;
  return true;
}

bool MemKv::erase(const char* key) {
  Hit h = tick(Op::Erase);
  if (dead_ || h.fired) return false;
  data_.erase(key);
  return true;
}

bool MemKv::peek(const char* key, std::vector<uint8_t>* out) const {
  std::map<std::string, std::vector<uint8_t> >::const_iterator it = data_.find(key);
  if (it == data_.end()) return false;
  if (out) *out = it->second;
  return true;
}
void MemKv::poke(const char* key, const uint8_t* d, size_t n) { data_[key].assign(d, d + n); }

}  // namespace pc

#endif  // !ARDUINO && !ESP_PLATFORM
