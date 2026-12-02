#pragma once
// pc_rfw_base.h -- BASE-CACHED REMOTE OTA, base side service (portable; the native glue only adds the App hold, the
// radio arbiter and esp_now_send). Owns: what the base learned about the paired remote (RCAP), the Offer decision
// (memoised verified cache only -- no SD access inside the PCN3 exchange), the PCF1 transfer server bound to the cached
// image, and the ConnView fields of the feature.
#include "pc_conn.h"
#include "pc_rfw_cache.h"
#include "pc_rfw_xfer.h"

namespace rfw {

class BaseService {
 public:
  explicit BaseService(RemoteCache& cache) : cache_(cache), rd_(*this) {}

  // PCN3 hooks (radio task, inside NowMain::receive)
  void learned(const uint8_t cap[CAP_SIZE]) {
    known_ = true; capable_ = capParse(cap, &cap_) && capOtaCapable(cap_);
    if (!capable_) memset(&cap_, 0, sizeof cap_);
  }
  // Index of the cached image this remote should get, or -1.
  int offerFor(const uint8_t cap[CAP_SIZE], Meta* m = nullptr) const {
    Cap c; Meta k;
    if (srv_.state() == FwServer::Sending || !capParse(cap, &c) || !capOtaCapable(c)) return -1;
    const int i = profileIndex(c.profile);
    if (i < 0 || !cache_.known(i, &k) || k.code <= c.code) return -1;
    if (m) *m = k;
    return i;
  }
  bool available(const uint8_t cap[CAP_SIZE]) const { return offerFor(cap) >= 0; }
  // After a committed FwStart pairing AND the caller's motor-safe hold + radio hold: arm the server.
  bool begin(const uint8_t key[32], const uint8_t self[6], const uint8_t peer[6], uint64_t session, const uint8_t cap[CAP_SIZE], uint32_t now) {
    Meta m; const int i = offerFor(cap, &m);
    if (i < 0) return false;
    Offer o; memset(&o, 0, sizeof o);
    memcpy(o.board, PROFILES[i].board, strlen(PROFILES[i].board)); memcpy(o.profile, PROFILES[i].name, strlen(PROFILES[i].name)); memcpy(o.label, m.label, 23);
    o.code = m.code; o.size = m.size; memcpy(o.sha, m.sha, 32); o.chip = PROFILES[i].chip;
    uint8_t kf[32]; fwKey(key, kf);
    slot_ = i; srv_.begin(kf, self, peer, session, o, now); pcr::secure_zero(kf, sizeof kf);
    last_ = FwServer::Sending;
    return true;
  }
  // PCF1 frame from the peer (radio task). true = reply must be sent.
  bool frame(const uint8_t* data, size_t len, const uint8_t src[6], uint32_t now, FwPacket& reply) {
    return srv_.receive(data, len, src, now, rd_, reply);
  }
  void tick(uint32_t now, bool cancel) { if (cancel) srv_.abort(StAborted); srv_.tick(now); if (srv_.state() != FwServer::Idle) last_ = srv_.state(); }
  bool active() const { return srv_.state() == FwServer::Sending; }
  bool finished() const { return srv_.state() == FwServer::Done || srv_.state() == FwServer::Failed; }
  void reset() { srv_.reset(); slot_ = -1; }
  const FwServer& server() const { return srv_; }

  // After a Wi-Fi check: refresh what is cached (verification of a just-written image is memoised by the publish).
  void refresh() { const bool p = cache_.present(); storage_ = p; for (int i = 0; i < PROFILE_COUNT; ++i) peeked_[i] = p && cache_.peek(i, &meta_[i]); }
  // Full verification of the cached images (pairing window opened): makes them offerable.
  void verify() { refresh(); for (int i = 0; i < PROFILE_COUNT; ++i) if (peeked_[i]) peeked_[i] = cache_.reverify(i, &meta_[i]); }
  // Registration preparation: the same full verification as verify(), as a bounded job (one SD section per step) so the
  // owner task keeps servicing its queues, cancellation and STOP.  prepareStep() true = finished; nothing is offerable before.
  void prepareStart() { refresh(); cache_.jobStart(peeked_); preparing_ = true; }
  bool prepareStep() {
    if (!preparing_) return true;
    if (cache_.jobStep()) return false;
    preparing_ = false; for (int i = 0; i < PROFILE_COUNT; ++i) if (peeked_[i]) peeked_[i] = cache_.known(i, &meta_[i]);
    return true;
  }
  void prepareAbort() { cache_.jobAbort(); preparing_ = false; }
  bool preparing() const { return preparing_; }

  void fill(pc::ConnView& v) const {
    v.rfw_storage = storage_;
    int i = (known_ && capable_) ? profileIndex(cap_.profile) : -1;
    if (i < 0) for (int k = 0; k < PROFILE_COUNT && i < 0; ++k) if (peeked_[k]) i = k;   // unknown remote: any cached image
    v.rfw_cached = i >= 0 && peeked_[i];
    memset(v.rfw_cached_ver, 0, sizeof v.rfw_cached_ver);
    if (v.rfw_cached) memcpy(v.rfw_cached_ver, meta_[i].label, 23);
    v.rfw_cached_code = v.rfw_cached ? meta_[i].code : 0;
    v.rfw_remote_known = known_; v.rfw_remote_capable = capable_;
    v.rfw_remote_profile = capable_ ? cap_.profile : 0; v.rfw_remote_code = capable_ ? cap_.code : 0;
    switch (last_) {
      case FwServer::Sending: v.rfw = pc::RfwXfer::Sending; break;
      case FwServer::Done: v.rfw = pc::RfwXfer::Done; break;
      case FwServer::Failed: v.rfw = pc::RfwXfer::Failed; break;
      default: v.rfw = pc::RfwXfer::Idle; break;
    }
    v.rfw_pct = srv_.pct(); v.rfw_status = last_ == FwServer::Idle ? 0 : srv_.status();
  }

 private:
  struct Rd : Reader {
    explicit Rd(BaseService& b) : b_(b) {}
    bool read(uint32_t off, uint8_t* buf, size_t n) override { return b_.slot_ >= 0 && b_.cache_.read(b_.slot_, off, buf, n); }
    BaseService& b_;
  };
  RemoteCache& cache_;
  Rd rd_;
  FwServer srv_;
  int slot_ = -1;
  FwServer::State last_ = FwServer::Idle;
  bool known_ = false, capable_ = false, storage_ = false, peeked_[PROFILE_COUNT] = {false, false, false};
  bool preparing_ = false;
  Cap cap_ = Cap();
  Meta meta_[PROFILE_COUNT] = {Meta(), Meta(), Meta()};
};

}  // namespace rfw
