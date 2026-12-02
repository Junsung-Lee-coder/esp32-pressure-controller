#pragma once
// pc_rfw_xfer.h -- BASE-CACHED REMOTE OTA transfer over the paired ESP-NOW link (PCF1 frames, see pc_rfw.h).
// Remote-driven stop-and-wait: the remote asks for the offer, then for each 176-byte window by offset; the base only
// answers authenticated frames of the armed session and never pushes. Both ends are portable state machines driven by
// receive()/poll()/tick() with an injected clock (host-tested over a lossy simulated link).
//
//  remote                         base
//  FwOfferReq           ->        FwOffer(board, profile, label, code, size, sha256, chip)
//  FwReq(off, len)      ->        FwData(off, len, bytes)          (repeat; retransmit on loss)
//  FwDone(status)       ->        FwAck(status)                    (status Ok = verified + boot slot selected)
//  FwAbort(status)     <->        FwAck / FwAbort                  (either side gives up; the old image stays)
#include "pc_rfw.h"
#include "pc_ota.h"

namespace rfw {

static const uint32_t SRV_IDLE_MS = 8000;       // base: no valid frame for this long -> Failed(Timeout)
static const uint32_t SRV_TOTAL_MS = 300000;    // base: whole session bound
static const uint32_t CLI_RETRY_MS = 40;        // remote: retransmit an unanswered request
static const uint16_t CLI_RETRIES = 50;         // remote: consecutive unanswered requests before giving up (~2 s)
static const uint32_t CLI_TOTAL_MS = 240000;    // remote: whole transfer bound
static const uint8_t CLI_TAIL_SENDS = 5;        // remote: FwDone/FwAbort repeats while waiting for FwAck

class Reader {
 public:
  virtual ~Reader() {}
  virtual bool read(uint32_t off, uint8_t* buf, size_t n) = 0;
};

// ------------------------------------------------------------------------------------------------ base side
class FwServer {
 public:
  enum State : uint8_t { Idle = 0, Sending, Done, Failed };
  void begin(const uint8_t kf[32], const uint8_t self[6], const uint8_t peer[6], uint64_t session, const Offer& offer, uint32_t now) {
    memcpy(kf_, kf, 32); memcpy(self_, self, 6); memcpy(peer_, peer, 6); session_ = session; offer_ = offer;
    st_ = Sending; status_ = StOk; high_ = 0; last_ = start_ = now;
  }
  // true = reply holds a signed frame to send to the peer
  bool receive(const uint8_t* data, size_t len, const uint8_t src[6], uint32_t now, Reader& rd, FwPacket& reply) {
    if (st_ == Idle || len != FW_SIZE || !data || memcmp(src, peer_, 6)) return false;
    FwPacket p; memcpy(p.b, data, len);
    if (!p.valid(kf_, peer_, self_) || p.session() != session_) return false;
    const uint8_t k = p.kind();
    if (st_ != Sending) {   // a finished session only acknowledges the peer's closing frames
      if (k == FwDone || k == FwAbort) out(reply, FwAck, 0, 0, p.status());
      else if (k == FwOfferReq || k == FwReq) out(reply, FwAbort, 0, 0, st_ == Done ? uint8_t(StOk) : status_);
      else return false;
      reply.sign(kf_);
      return true;
    }
    last_ = now;
    switch (k) {
      case FwOfferReq: out(reply, FwOffer, 0, OFFER_SIZE, 0); offerPack(offer_, reply.data()); break;
      case FwReq: {
        const uint32_t off = p.off(); const uint16_t n = p.len();
        if (n == 0 || n > FW_DATA || off >= offer_.size || n > offer_.size - off) { fail(StSize); out(reply, FwAbort, 0, 0, StSize); break; }
        out(reply, FwData, off, n, 0);
        if (!rd.read(off, reply.data(), n)) { fail(StStorage); out(reply, FwAbort, 0, 0, StStorage); break; }
        if (off + n > high_) high_ = off + n;
        break;
      }
      case FwDone:
        if (p.status() == StOk && high_ == offer_.size) st_ = Done; else fail(p.status() ? p.status() : uint8_t(StAborted));
        out(reply, FwAck, 0, 0, p.status()); break;
      case FwAbort: fail(p.status() ? p.status() : uint8_t(StAborted)); out(reply, FwAck, 0, 0, p.status()); break;
      default: return false;
    }
    reply.sign(kf_);
    return true;
  }
  void tick(uint32_t now) {
    if (st_ == Sending && (uint32_t(now - last_) >= SRV_IDLE_MS || uint32_t(now - start_) >= SRV_TOTAL_MS)) fail(StTimeout);
  }
  void abort(uint8_t why) { if (st_ == Sending) fail(why); }
  void reset() { st_ = Idle; status_ = StOk; high_ = 0; pcr::secure_zero(kf_, sizeof kf_); }
  State state() const { return st_; }
  bool sending() const { return st_ == Sending; }
  uint8_t status() const { return status_; }
  uint8_t pct() const { return offer_.size ? uint8_t((uint64_t)high_ * 100u / offer_.size) : 0; }
  uint64_t session() const { return session_; }
  const Offer& offer() const { return offer_; }

 private:
  void fail(uint8_t why) { st_ = Failed; status_ = why ? why : uint8_t(StAborted); }
  void out(FwPacket& r, uint8_t kind, uint32_t off, uint16_t n, uint8_t status) {
    r.init(kind, session_, off, n, self_, peer_); r.b[6] = status;   // signed by the caller once the payload is filled
  }
  uint8_t kf_[32] = {0}, self_[6] = {0}, peer_[6] = {0};
  uint64_t session_ = 0; Offer offer_ = Offer();
  State st_ = Idle; uint8_t status_ = StOk; uint32_t high_ = 0, last_ = 0, start_ = 0;
};

// ------------------------------------------------------------------------------------------------ remote side
class FwClient {
 public:
  enum State : uint8_t { Idle = 0, WaitOffer, Receiving, Closing, Done, Failed };
  void begin(const uint8_t kf[32], const uint8_t self[6], const uint8_t peer[6], uint64_t session, const char* profile, uint32_t code,
             r3::OtaIo& flash, uint32_t now) {
    memcpy(kf_, kf, 32); memcpy(self_, self, 6); memcpy(peer_, peer, 6); session_ = session; flash_ = &flash; code_ = code;
    profile_ = profileByName(profile); begun_ = false; off_ = 0; tries_ = 0; tail_ = 0; start_ = now; due_ = now; send_now_ = true;
    status_ = StOk; st_ = profile_ ? WaitOffer : Failed; if (!profile_) status_ = StIdentity;
    memset(&offer_, 0, sizeof offer_);
  }
  // Inbound PCF1 frame (anything else is ignored).
  void receive(const uint8_t* data, size_t len, const uint8_t src[6], uint32_t now) {
    if (st_ == Idle || st_ == Done || st_ == Failed || len != FW_SIZE || !data || memcmp(src, peer_, 6)) return;
    FwPacket p; memcpy(p.b, data, len);
    if (!p.valid(kf_, peer_, self_) || p.session() != session_) return;
    const uint8_t k = p.kind();
    if (k == FwAbort && st_ != Closing) { giveUp(StAborted, false); return; }
    if (st_ == WaitOffer && k == FwOffer) { takeOffer(p, now); return; }
    if (st_ == Receiving && k == FwData && p.off() == off_ && p.len() == want()) { takeData(p.data(), p.len(), now); return; }
    if (st_ == Closing && (k == FwAck || k == FwAbort)) { st_ = closing_ok_ ? Done : Failed; return; }
  }
  // true = out holds the next frame to transmit now
  bool poll(uint32_t now, FwPacket& out) {
    if (st_ == Idle || st_ == Done || st_ == Failed) return false;
    if (uint32_t(now - start_) >= CLI_TOTAL_MS && st_ != Closing) { giveUp(StTimeout, true); }
    if (!send_now_ && int32_t(now - due_) < 0) return false;
    send_now_ = false; due_ = now + CLI_RETRY_MS;
    if (st_ == Closing) {
      if (tail_ >= CLI_TAIL_SENDS) { st_ = closing_ok_ ? Done : Failed; return false; }   // FwAck lost: the outcome stands
      ++tail_; frame(out, closing_ok_ ? FwDone : FwAbort, 0, 0, status_); return true;
    }
    if (++tries_ > CLI_RETRIES) { giveUp(StTimeout, true); return poll(now, out); }
    if (st_ == WaitOffer) frame(out, FwOfferReq, 0, 0, 0);
    else frame(out, FwReq, off_, want(), 0);
    return true;
  }
  State state() const { return st_; }
  uint8_t status() const { return status_; }
  bool reboot() const { return st_ == Done && closing_ok_; }   // new image verified and selected: restart into it
  uint8_t pct() const { return offer_.size ? uint8_t((uint64_t)off_ * 100u / offer_.size) : 0; }
  const Offer& offer() const { return offer_; }

 private:
  uint16_t want() const { const uint32_t left = offer_.size - off_; return uint16_t(left < FW_DATA ? left : FW_DATA); }
  void frame(FwPacket& out, uint8_t kind, uint32_t off, uint16_t n, uint8_t status) {
    out.init(kind, session_, off, n, self_, peer_); out.b[6] = status; out.sign(kf_);
  }
  void giveUp(uint8_t why, bool tell) {
    if (begun_) { flash_->abort(); begun_ = false; }
    status_ = why; closing_ok_ = false;
    if (tell) { st_ = Closing; tail_ = 0; send_now_ = true; } else st_ = Failed;
  }
  void takeOffer(const FwPacket& p, uint32_t now) {
    Offer o;
    if (p.len() != OFFER_SIZE || !offerParse(p.data(), OFFER_SIZE, &o)) { giveUp(StIdentity, true); return; }
    offer_ = o;
    if (strcmp(o.board, profile_->board) || strcmp(o.profile, profile_->name) || o.chip != profile_->chip) { giveUp(StIdentity, true); return; }
    if (o.size < IMG_CHECK || o.size > SLOT) { giveUp(StSize, true); return; }
    if (o.code <= code_) { giveUp(StNotNewer, true); return; }
    if (!versionMarker(o.label, marker_, sizeof marker_) || !binding(profile_->name, binding_, sizeof binding_)) { giveUp(StIdentity, true); return; }
    mk_.reset(marker_); bd_.reset(binding_); hs_.init();
    begun_ = true;
    if (!flash_->begin(o.size)) { giveUp(StFlash, true); return; }
    st_ = Receiving; off_ = 0; tries_ = 0; send_now_ = true; (void)now;
  }
  void takeData(const uint8_t* d, uint16_t n, uint32_t now) {
    if (off_ == 0 && !imageHeaderOk(d, n, profile_->chip)) { giveUp(StImage, true); return; }   // first window is exactly 176 bytes
    if (!flash_->write(d, n)) { giveUp(StFlash, true); return; }
    hs_.update(d, n); mk_.feed(d, n); bd_.feed(d, n); off_ += n; tries_ = 0; send_now_ = true; (void)now;
    if (off_ < offer_.size) return;
    uint8_t h[32]; hs_.final(h);
    if (!pcr::ct_equal(h, offer_.sha, 32)) { giveUp(StHash, true); return; }
    if (mk_.found() != 1 || bd_.found() != 1 || !flash_->finish()) { giveUp(StImage, true); return; }
    pcr::Sha256 rb; uint8_t buf[FW_DATA];
    for (uint32_t o = 0; o < offer_.size;) {
      const size_t k = (offer_.size - o) < sizeof buf ? (size_t)(offer_.size - o) : sizeof buf;
      if (!flash_->read(o, buf, k)) { giveUp(StFlash, true); return; }
      rb.update(buf, k); o += (uint32_t)k;
    }
    rb.final(h);
    if (!pcr::ct_equal(h, offer_.sha, 32)) { giveUp(StHash, true); return; }
    if (!flash_->select()) { giveUp(StFlash, true); return; }
    begun_ = false; closing_ok_ = true; status_ = StOk; st_ = Closing; tail_ = 0; send_now_ = true;
  }

  uint8_t kf_[32] = {0}, self_[6] = {0}, peer_[6] = {0};
  uint64_t session_ = 0; r3::OtaIo* flash_ = nullptr; const Profile* profile_ = nullptr; uint32_t code_ = 0;
  Offer offer_ = Offer(); State st_ = Idle; uint8_t status_ = StOk; bool begun_ = false, closing_ok_ = false, send_now_ = false;
  uint32_t off_ = 0, start_ = 0, due_ = 0; uint16_t tries_ = 0; uint8_t tail_ = 0;
  char marker_[48] = {0}, binding_[80] = {0}; Matcher mk_, bd_; pcr::Sha256 hs_;
};

}  // namespace rfw
