#pragma once
// pc_rfw_cache.h -- BASE-CACHED REMOTE OTA: the base's SD cache of verified remote images (/pcfw), one slot per remote
// profile (index = rfw::PROFILES order: 0 = D3, 1 = D10, 2 = C3 D3). Portable (host-tested on pc::MemFs).
//  * Writer (pcota::RemoteStore::sink): begin = clean temp + free-space check, write = append to <stem>.tmp,
//    finish = size check, read = readback of the temp, select = PUBLISH, abort = delete temp.
//  * Publish only to the inactive .b0/.m0 or .b1/.m1 pair. The selected verified pair and legacy
//    .bin/.met remain untouched until a complete newer bank wins. Boot/use scan metadata and fully
//    hash candidate images; torn inactive files are never offered. All paths remain under /pcfw.
//  * Every SD operation runs inside IoGate::enter()/exit() (the App's program-file I/O gate) because the cache is driven
//    from the radio task while the UI task may use the same card.
#include "pc_fs.h"
#include "pc_ota_pull.h"
#include "pc_rfw.h"
#include <stdint.h>
#include <string.h>

namespace rfw {

class IoGate {
 public:
  virtual ~IoGate() {}
  virtual bool enter() = 0;   // false = the card is busy (caller fails the operation; no SD access happened)
  virtual void exit() = 0;
  virtual void idle() {}      // between verification chunks (task heartbeat / yield)
};

static const size_t META_SIZE = 128;
static const uint32_t FREE_MARGIN = 64u * 1024u;
struct Meta { uint8_t profile; uint32_t code; uint32_t size; uint8_t sha[32]; char label[24]; };

inline void metaPack(const Meta& m, uint8_t out[META_SIZE]) {
  memset(out, 0, META_SIZE);
  memcpy(out, "PCFWMET1", 8); out[8] = m.profile; r3::put32(out + 12, m.code); r3::put32(out + 16, m.size);
  memcpy(out + 20, m.sha, 32); memcpy(out + 52, m.label, 23);
  pcr::Sha256 h; h.update(out, 96); h.final(out + 96);
}
inline bool metaParse(const uint8_t* in, size_t n, Meta* m) {
  memset(m, 0, sizeof *m);
  if (n != META_SIZE || memcmp(in, "PCFWMET1", 8) || in[9] || in[10] || in[11] || !profileByCode(in[8])) return false;
  uint8_t d[32]; pcr::Sha256 h; h.update(in, 96); h.final(d);
  if (!pcr::ct_equal(d, in + 96, 32)) return false;
  for (int i = 75; i < 96; ++i) if (in[i]) return false;
  m->profile = in[8]; m->code = r3::u32(in + 12); m->size = r3::u32(in + 16); memcpy(m->sha, in + 20, 32); memcpy(m->label, in + 52, 23);
  return m->code != 0 && m->size >= 176 && m->size <= SLOT && fieldOk(in + 52, 24);
}

class RemoteCache : public pcota::RemoteStore {
 public:
  RemoteCache(pc::Fs& fs, IoGate& gate) : fs_(fs), gate_(gate), w_(*this) {}

  bool present() override { Gate g(gate_); const bool p = g && fs_.present(); if (g && !p) forget(); return p; }
  // Valid image for slot i: metadata self-check, file size and a fresh full SHA-256.
  // A same-boot memo is not evidence that removable media still contains those bytes.
  bool cached(int i, uint32_t* code, uint8_t sha[32]) override {
    Meta m;
    if (!reverify(i, &m)) return false;
    if (code) *code = m.code;
    if (sha) memcpy(sha, m.sha, 32);
    return true;
  }
  r3::OtaIo* sink(int i, const pcota::Manifest& m) override {
    const Profile* p = (i >= 0 && i < PROFILE_COUNT) ? &PROFILES[i] : nullptr;
    if (!p || strcmp(m.profile, p->name) || m.size == 0 || m.size > SLOT || w_.busy) return nullptr;
    w_.slot = i; w_.meta.profile = p->code; w_.meta.code = m.code; w_.meta.size = m.size; memcpy(w_.meta.sha, m.sha256, 32);
    memset(w_.meta.label, 0, sizeof w_.meta.label); memcpy(w_.meta.label, m.version, 23);
    return &w_;
  }
  bool info(int i, Meta* out) {
    if (out) memset(out, 0, sizeof *out);
    if (i < 0 || i >= PROFILE_COUNT || w_.busy) return false;
    if (!ok_[i] && !verify(i)) return false;
    if (out) *out = meta_[i];
    return true;
  }
  // Fresh full re-hash from SD, ignoring the memo (pairing window opened: the card may have changed since the publish).
  bool reverify(int i, Meta* out) {
    if (out) memset(out, 0, sizeof *out);
    if (i < 0 || i >= PROFILE_COUNT || w_.busy) return false;
    ok_[i] = false;
    return info(i, out);
  }
  // Memoised verification only (no SD access): what the Offer decision inside the PCN3 exchange may use.
  bool known(int i, Meta* out) const {
    if (out) memset(out, 0, sizeof *out);
    if (i < 0 || i >= PROFILE_COUNT || w_.busy || !ok_[i]) return false;
    if (out) *out = meta_[i];
    return true;
  }
  // Metadata only (self-checked, NOT re-hashed): display before the image is verified.
  bool peek(int i, Meta* out) {
    if (out) memset(out, 0, sizeof *out);
    if (i < 0 || i >= PROFILE_COUNT || w_.busy) return false;
    if (ok_[i]) { if (out) *out = meta_[i]; return true; }
    char path[24]; uint8_t mb[META_SIZE]; size_t n = 0; Meta m, best; bool found = false;
    for (int bank = -1; bank < 2; ++bank) {
      bankName(i, bank, true, path);
      Gate g(gate_);
      if (!g || !fs_.present() || !fs_.readAll(path, mb, sizeof mb, &n) ||
          !metaParse(mb, n, &m) || m.profile != PROFILES[i].code) continue;
      if (!found || m.code >= best.code) { best = m; found = true; }
    }
    if (found && out) *out = best;
    return found;
  }
  // Exact window of the verified image of slot i (the transfer server's source).
  bool read(int i, uint32_t off, uint8_t* buf, size_t n) {
    if (i < 0 || i >= PROFILE_COUNT || !ok_[i] || (uint64_t)off + n > meta_[i].size) return false;
    char path[24]; bankName(i, bank_[i], false, path);
    Gate g(gate_);
    return g && fs_.readAt(path, off, buf, n);
  }
  void forget() { for (int i = 0; i < PROFILE_COUNT; ++i) ok_[i] = false; }
  // ---- Bounded verification job of the registration preparation (rfw::BaseService::prepare*).  The same checks as
  // verify()/verifyPair() -- metadata probe and self-check, exact size, a fresh full SHA-256 of the image in 512-byte chunks
  // under the IO gate, the newest complete bank, an IO error fails the slot -- split into steps of at most one SD section, so
  // the owner task keeps servicing its queues, cancellation and STOP between the steps.  Every memo is cleared at the start; a
  // slot's memo is set only when that slot is completely checked; abort clears the memos again.
  void jobStart(const bool want[PROFILE_COUNT]) {
    job_ = Job(); for (int i = 0; i < PROFILE_COUNT; ++i) { job_.want[i] = want[i]; ok_[i] = false; }
    job_.running = true; job_.slot = -1; nextSlot();
  }
  bool jobRunning() const { return job_.running; }
  // One step (at most one gated SD section).  true = more work remains.
  bool jobStep() {
    if (!job_.running) return false;
    const int i = job_.slot;
    if (w_.busy) { job_.io_error = true; finishSlot(); return job_.running; }   // a cache writer owns the card: not offerable
    if (!job_.hashing) {
      char path[24]; uint8_t mb[META_SIZE]; size_t n = 0; uint32_t ms = 0, sz = 0; bool ioErr = false, absent = false;
      bankName(i, job_.bank, true, path); bankName(i, job_.bank, false, job_.image);
      { Gate g(gate_);
        if (!g || !fs_.present()) ioErr = true;
        else { const pc::FsState metaState = fs_.probe(path, &ms), imageState = fs_.probe(job_.image, &sz);
          if (metaState == pc::FsState::Unknown || imageState == pc::FsState::Unknown) ioErr = true;
          else if (metaState == pc::FsState::Absent || imageState == pc::FsState::Absent || ms != META_SIZE) absent = true;
          else if (!fs_.readAll(path, mb, sizeof mb, &n)) ioErr = true; } }
      if (ioErr) { job_.io_error = true; nextBank(); return job_.running; }
      if (absent || !metaParse(mb, n, &job_.m) || job_.m.profile != PROFILES[i].code || sz != job_.m.size) { nextBank(); return job_.running; }
      job_.h = pcr::Sha256(); job_.off = 0; job_.hashing = true; return true;
    }
    const size_t k = (job_.m.size - job_.off) < sizeof buf_ ? (size_t)(job_.m.size - job_.off) : sizeof buf_;
    { Gate g(gate_); if (!g || !fs_.readAt(job_.image, job_.off, buf_, k)) { job_.io_error = true; job_.hashing = false; nextBank(); return job_.running; } }
    job_.h.update(buf_, k); job_.off += (uint32_t)k;
    if (job_.off < job_.m.size) return true;
    uint8_t d[32]; job_.h.final(d); job_.hashing = false;
    if (pcr::ct_equal(d, job_.m.sha, 32) && (!job_.found || job_.m.code >= job_.best.code)) { job_.best = job_.m; job_.chosen = job_.bank; job_.found = true; }
    nextBank(); return job_.running;
  }
  void jobAbort() { for (int i = 0; i < PROFILE_COUNT; ++i) ok_[i] = false; job_ = Job(); }

 private:
  struct Gate {
    IoGate& g; bool held;
    explicit Gate(IoGate& x) : g(x), held(x.enter()) {}
    ~Gate() { if (held) g.exit(); }
    explicit operator bool() const { return held; }
  };
  static void name(int i, const char* ext, char out[24]) {
    size_t p = 0; out[0] = 0; cat(out, 24, &p, "/pcfw/"); cat(out, 24, &p, PROFILES[i].stem); cat(out, 24, &p, ext);
  }
  static void bankName(int i, int bank, bool metadata, char out[24]) {
    name(i, bank < 0 ? (metadata ? ".met" : ".bin") :
         bank == 0 ? (metadata ? ".m0" : ".b0") : (metadata ? ".m1" : ".b1"), out);
  }
  bool verifyPair(int i, int bank, Meta* out) {
    char path[24], image[24]; uint8_t mb[META_SIZE]; size_t n = 0; Meta m; uint32_t sz = 0, ms = 0;
    bankName(i, bank, true, path);
    bankName(i, bank, false, image);
    { Gate g(gate_); if (!g || !fs_.present()) { io_error_ = true; return false; }
      const pc::FsState metaState = fs_.probe(path, &ms), imageState = fs_.probe(image, &sz);
      if (metaState == pc::FsState::Unknown || imageState == pc::FsState::Unknown) { io_error_ = true; return false; }
      if (metaState == pc::FsState::Absent || imageState == pc::FsState::Absent || ms != META_SIZE) return false;
      if (!fs_.readAll(path, mb, sizeof mb, &n)) { io_error_ = true; return false; }
    }
    if (!metaParse(mb, n, &m) || m.profile != PROFILES[i].code) return false;
    strcpy(path, image);
    if (sz != m.size) return false;
    pcr::Sha256 h;
    for (uint32_t off = 0; off < m.size;) {
      const size_t k = (m.size - off) < sizeof buf_ ? (size_t)(m.size - off) : sizeof buf_;
      { Gate g(gate_); if (!g || !fs_.readAt(path, off, buf_, k)) { io_error_ = true; return false; } }
      h.update(buf_, k); off += (uint32_t)k;
      gate_.idle();
    }
    uint8_t d[32]; h.final(d);
    if (!pcr::ct_equal(d, m.sha, 32)) return false;
    if (out) *out = m;
    return true;
  }
  bool verify(int i) {
    ok_[i] = false; io_error_ = false;
    bool found = false; Meta best = Meta(); int chosen = -1;
    // Legacy is read-only. Only a complete, fully hashed bank is selectable.
    for (int b = -1; b < 2; ++b) {
      Meta candidate;
      if (verifyPair(i, b, &candidate) && (!found || candidate.code >= best.code)) {
        best = candidate; chosen = b; found = true;
      }
    }
    if (!found || io_error_) return false;
    meta_[i] = best; bank_[i] = chosen; ok_[i] = true;
    return true;
  }

  class Writer : public r3::OtaIo {
   public:
    explicit Writer(RemoteCache& c) : c_(c) {}
    bool begin(uint32_t size) override {
      if (busy || slot < 0 || size != meta.size) return false;
      const bool old = c_.reverify(slot, nullptr);
      // Even if an older bank is readable, an unreadable bank may be the newest
      // valid publication. Do not guess which bank is safe to overwrite.
      if (c_.io_error_) return false;
      targetBank = old && c_.bank_[slot] == 0 ? 1 : 0;
      busy = true; c_.ok_[slot] = false; have_ = 0;
      char tmp[24]; name(slot, ".tmp", tmp);
      Gate g(c_.gate_);
      if (!g || !c_.fs_.present() || !c_.fs_.mkdir("/pcfw")) return false;
      if (c_.fs_.exists(tmp) && !c_.fs_.remove(tmp)) return false;
      return c_.fs_.freeBytes() >= (uint64_t)size + FREE_MARGIN;
    }
    bool write(const uint8_t* p, size_t n) override {
      if (!busy || have_ + n > meta.size) return false;
      char tmp[24]; name(slot, ".tmp", tmp);
      Gate g(c_.gate_);
      if (!g || !c_.fs_.append(tmp, p, n)) return false;
      have_ += (uint32_t)n; return true;
    }
    bool finish() override {
      if (!busy || have_ != meta.size) return false;
      char tmp[24]; name(slot, ".tmp", tmp); uint32_t sz = 0;
      Gate g(c_.gate_);
      return g && c_.fs_.size(tmp, &sz) && sz == meta.size;
    }
    bool read(uint32_t off, uint8_t* p, size_t n) override {
      if (!busy || (uint64_t)off + n > meta.size) return false;
      char tmp[24]; name(slot, ".tmp", tmp);
      Gate g(c_.gate_);
      return g && c_.fs_.readAt(tmp, off, p, n);
    }
    bool select() override {
      if (!busy) return false;
      // Re-admit before bank removal: lookup/card state may change while staging.
      // Never overwrite a bank which has since become the selected newest pair.
      const bool old = c_.verify(slot);
      if (c_.io_error_ || (old && c_.bank_[slot] == targetBank)) { abort(); return false; }
      char tmp[24], bin[24], met[24], mtp[24]; name(slot, ".tmp", tmp); bankName(slot, targetBank, false, bin); bankName(slot, targetBank, true, met); name(slot, ".mtp", mtp);
      uint8_t mb[META_SIZE]; metaPack(meta, mb);
      bool ok;
      { Gate g(c_.gate_);
        uint32_t staged = 0;
        const pc::FsState mt = g ? c_.fs_.probe(met) : pc::FsState::Unknown;
        const pc::FsState bn = g ? c_.fs_.probe(bin) : pc::FsState::Unknown;
        const pc::FsState mp = g ? c_.fs_.probe(mtp) : pc::FsState::Unknown;
        const pc::FsState tp = g ? c_.fs_.probe(tmp, &staged) : pc::FsState::Unknown;
        ok = g && mt != pc::FsState::Unknown && bn != pc::FsState::Unknown && mp != pc::FsState::Unknown &&
             tp == pc::FsState::Present && staged == meta.size &&
             (mt == pc::FsState::Absent || c_.fs_.remove(met)) && (bn == pc::FsState::Absent || c_.fs_.remove(bin)) && c_.fs_.rename(tmp, bin) &&
             (mp == pc::FsState::Absent || c_.fs_.remove(mtp)) && c_.fs_.writeAll(mtp, mb, sizeof mb) && c_.fs_.rename(mtp, met); }
      if (!ok) { abort(); return false; }
      busy = false;
      Meta checked;
      return c_.reverify(slot, &checked) && checked.code == meta.code &&
             pcr::ct_equal(checked.sha, meta.sha, 32);
    }
    void abort() override {
      if (!busy) return;
      busy = false;
      char tmp[24], mtp[24]; name(slot, ".tmp", tmp); name(slot, ".mtp", mtp);
      Gate g(c_.gate_);
      if (g) { c_.fs_.remove(tmp); c_.fs_.remove(mtp); }
    }
    int slot = -1, targetBank = 0; bool busy = false; Meta meta = Meta();
   private:
    RemoteCache& c_; uint32_t have_ = 0;
  };

  struct Job {
    bool running = false, hashing = false, found = false, io_error = false;
    bool want[PROFILE_COUNT] = {false, false, false};
    int slot = -1, bank = -1, chosen = -1;
    uint32_t off = 0;
    Meta m = Meta(), best = Meta();
    pcr::Sha256 h;
    char image[24] = {0};
  };
  void nextBank() { if (++job_.bank < 2) return; finishSlot(); }
  void finishSlot() {   // same decision as verify(): the newest fully hashed bank, unless an IO error happened in the slot
    const int i = job_.slot;
    if (job_.found && !job_.io_error) { meta_[i] = job_.best; bank_[i] = job_.chosen; ok_[i] = true; } else ok_[i] = false;
    nextSlot();
  }
  void nextSlot() {
    do { ++job_.slot; } while (job_.slot < PROFILE_COUNT && !job_.want[job_.slot]);
    job_.bank = -1; job_.found = false; job_.io_error = false; job_.hashing = false; job_.chosen = -1; job_.best = Meta();
    if (job_.slot >= PROFILE_COUNT) job_.running = false;
  }
  Job job_;
  pc::Fs& fs_; IoGate& gate_;
  Writer w_;
  Meta meta_[PROFILE_COUNT] = {Meta(), Meta(), Meta()};
  bool ok_[PROFILE_COUNT] = {false, false, false};
  int bank_[PROFILE_COUNT] = {-1, -1, -1};
  bool io_error_ = false;
  uint8_t buf_[512] = {0};
};

// The release's remote targets (one per profile) for pcota::RemoteJob.
class Targets {
 public:
  Targets() {
    for (int i = 0; i < PROFILE_COUNT; ++i) {
      binding(PROFILES[i].name, bind_[i], sizeof bind_[i]);
      pcota::RemoteTarget& t = t_[i];
      t.manifest = PROFILES[i].manifest; t.board = PROFILES[i].board; t.profile = PROFILES[i].name; t.idf = IDF; t.chip = PROFILES[i].chip; t.slot = SLOT;
      t.marker_prefix = MARKER_PREFIX; t.binding = bind_[i];
    }
  }
  const pcota::RemoteTarget* get() const { return t_; }
  int count() const { return PROFILE_COUNT; }
 private:
  char bind_[PROFILE_COUNT][80];
  pcota::RemoteTarget t_[PROFILE_COUNT];
};

}  // namespace rfw
