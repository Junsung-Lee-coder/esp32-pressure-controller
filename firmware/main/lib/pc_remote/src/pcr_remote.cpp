// RemoteLink: remote side (button gestures -> PRESS bursts / pairing session).
#include <string.h>

#include "pc_remote.h"

namespace pcr {

namespace {
const uint8_t BASEPOINT[32] = {9};
const uint64_t COUNTER_SPACE = 0x100000000ull;  // counters 1 .. 2^32-1 are usable

uint32_t le32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
uint64_t le64(const uint8_t* p) { return (uint64_t)le32(p) | ((uint64_t)le32(p + 4) << 32); }
void put_le64(uint8_t* p, uint64_t v) {
  for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i));
}
}  // namespace

RemoteLink::RemoteLink(Storage& st, RandomFn rng, const RemoteConfig& cfg)
    : st_(st), rng_(rng), cfg_(cfg), rec_(st, "pcr_rec"), paired_(false), limit_(1), next_ctr_(1),
      last_now_(0), qh_(0), qn_(0), seq_(0), rstate_(R_IDLE), start_ms_(0), amask_(0),
      pend_confirm_(false), reveal_bursts_(0) {
  memset(rid_, 0, sizeof rid_);
  memset(key_, 0, sizeof key_);
  memset(q_, 0, sizeof q_);
  memset(sid_, 0, sizeof sid_);
  memset(sk_, 0, sizeof sk_);
  memset(pkr_, 0, sizeof pkr_);
  memset(nr_, 0, sizeof nr_);
  memset(commit_, 0, sizeof commit_);
  memset(&job_, 0, sizeof job_);
  memset(abuf_, 0, sizeof abuf_);
  memset(pkm_, 0, sizeof pkm_);
  memset(nm_, 0, sizeof nm_);
  memset(shared_, 0, sizeof shared_);
  memset(th_, 0, sizeof th_);
  memset(sas_, 0, sizeof sas_);
  memset(&keys_, 0, sizeof keys_);
  memset(ctag_, 0, sizeof ctag_);
  memset(ftag_, 0, sizeof ftag_);
  memset(pend_tag_, 0, sizeof pend_tag_);
}

RemoteLink::~RemoteLink() {
  secure_zero(key_, sizeof key_);
  endSession();
}

bool RemoteLink::begin() {
  paired_ = false;
  limit_ = 1;
  uint8_t p[SlotRecord::MAX_PAYLOAD];
  size_t n = 0;
  bool ok = true;
  if (rec_.load(p, sizeof p, &n)) {
    if (n == 1 + 4 + 32 + 8) {
      limit_ = le64(p + 37);
      if (limit_ < 1) limit_ = 1;
      if (p[0] == 1) {
        paired_ = true;
        memcpy(rid_, p + 1, 4);
        memcpy(key_, p + 5, 32);
      }
    } else {
      ok = false;
    }
  }
  // Counters below limit_ may already have been used before the last reset: never use them again.
  next_ctr_ = limit_;
  return ok;
}

void RemoteLink::emit(RemoteEventType t, Reason r, uint32_t counter, const char* sas) {
  if (qn_ == 8) {
    qh_ = (uint8_t)((qh_ + 1) & 7);
    qn_--;
  }
  RemoteEvent& e = q_[(qh_ + qn_) & 7];
  memset(&e, 0, sizeof e);
  e.type = t;
  e.reason = r;
  e.counter = counter;
  e.seq = ++seq_;
  e.at_ms = last_now_;
  if (sas) memcpy(e.sas, sas, 7);
  qn_++;
}

bool RemoteLink::nextEvent(RemoteEvent& e) {
  if (qn_ == 0) return false;
  e = q_[qh_];
  qh_ = (uint8_t)((qh_ + 1) & 7);
  qn_--;
  return true;
}

bool RemoteLink::writeRecord(bool paired, const uint8_t* rid, const uint8_t* key, uint64_t reserved_until) {
  uint8_t p[45];
  memset(p, 0, sizeof p);
  p[0] = paired ? 1 : 0;
  if (paired) {
    memcpy(p + 1, rid, 4);
    memcpy(p + 5, key, 32);
  }
  put_le64(p + 37, reserved_until);
  bool ok = rec_.store(p, sizeof p);
  secure_zero(p, sizeof p);
  return ok;
}

// Reserve a block of counters in flash BEFORE any counter of the block is used.
bool RemoteLink::reserve() {
  if (next_ctr_ < limit_) return true;
  if (next_ctr_ >= COUNTER_SPACE) {
    emit(RemoteEventType::CounterExhausted, Reason::CounterExhausted);
    return false;
  }
  uint64_t nl = next_ctr_ + cfg_.counter_block;
  if (nl > COUNTER_SPACE) nl = COUNTER_SPACE;
  if (nl <= next_ctr_) nl = next_ctr_ + 1;
  if (!writeRecord(true, rid_, key_, nl)) {
    emit(RemoteEventType::StorageFault, Reason::StorageFail);
    return false;
  }
  limit_ = nl;
  return true;
}

bool RemoteLink::pressShort(uint32_t now_ms) {
  last_now_ = now_ms;
  if (rstate_ != R_IDLE) {
    emit(RemoteEventType::Busy);
    return false;
  }
  if (!paired_) {
    emit(RemoteEventType::NotPaired);
    return false;
  }
  if (!reserve()) return false;
  uint32_t ctr = (uint32_t)next_ctr_;
  next_ctr_++;
  uint8_t mac[wire::MAC_LEN];
  press_mac(key_, rid_, ctr, mac);
  uint8_t body[wire::LEN_PRESS];
  size_t bl = wire::enc_press(body, rid_, ctr, mac);
  uint8_t frames[3][31];
  uint8_t lens[3];
  memset(frames[0], 0, 31);
  lens[0] = (uint8_t)wire::ad_wrap(frames[0], body, bl);
  adv_.set(frames, lens, 1, wire::F_PRESS, cfg_.press_burst_ms, cfg_.press_burst_ms, cfg_.adv_interval_ms, now_ms);
  emit(RemoteEventType::PressSent, Reason::None, ctr);
  return true;
}

bool RemoteLink::unpairLocal() {
  endSession();
  adv_.off();
  secure_zero(key_, sizeof key_);
  memset(rid_, 0, sizeof rid_);
  bool was = paired_;
  paired_ = false;
  bool ok = writeRecord(false, 0, 0, limit_);
  if (!ok) emit(RemoteEventType::StorageFault, Reason::StorageFail);
  if (was) emit(RemoteEventType::Unpaired);
  return ok;
}

// ---- pairing ------------------------------------------------------------------------------------

bool RemoteLink::startPairing(uint32_t now_ms) {
  last_now_ = now_ms;
  if (rstate_ != R_IDLE) return false;
  uint8_t sid[2], sk[32], nr[16];
  if (!rng_(sid, 2) || !rng_(sk, 32) || !rng_(nr, 16)) {
    secure_zero(sk, sizeof sk);
    emit(RemoteEventType::PairingFailed, Reason::RngFail);
    return false;
  }
  memcpy(sid_, sid, 2);
  memcpy(sk_, sk, 32);
  memcpy(nr_, nr, 16);
  secure_zero(sk, sizeof sk);
  adv_.off();
  amask_ = 0;
  pend_confirm_ = false;
  reveal_bursts_ = 0;
  memset(sas_, 0, sizeof sas_);
  start_ms_ = now_ms;
  x25519_job_init(job_, sk_, BASEPOINT);
  rstate_ = R_KEYGEN;
  emit(RemoteEventType::PairingStarted);
  return true;
}

void RemoteLink::cancel() {
  if (rstate_ == R_IDLE) return;
  failSession(Reason::Cancelled);
}

void RemoteLink::endSession() {
  secure_zero(sk_, sizeof sk_);
  secure_zero(shared_, sizeof shared_);
  secure_zero(&keys_, sizeof keys_);
  secure_zero(ctag_, sizeof ctag_);
  secure_zero(ftag_, sizeof ftag_);
  x25519_job_wipe(job_);
  rstate_ = R_IDLE;
  amask_ = 0;
  pend_confirm_ = false;
}

void RemoteLink::failSession(Reason r) {
  endSession();
  adv_.off();
  emit(RemoteEventType::PairingFailed, r);
}

void RemoteLink::startHello(uint32_t now) {
  uint8_t frames[3][31];
  uint8_t lens[3];
  uint8_t body[wire::LEN_FRAG];
  const uint8_t* parts[3] = {pkr_, pkr_ + 16, commit_};
  for (uint8_t i = 0; i < 3; i++) {
    size_t bl = wire::enc_frag(body, wire::F_HELLO, sid_, i, parts[i]);
    memset(frames[i], 0, 31);
    lens[i] = (uint8_t)wire::ad_wrap(frames[i], body, bl);
  }
  adv_.set(frames, lens, 3, wire::F_HELLO, cfg_.frag_slot_ms, cfg_.hello_phase_ms, cfg_.adv_interval_ms, now);
}

void RemoteLink::startReveal(uint32_t now) {
  uint8_t frames[3][31];
  uint8_t lens[3];
  uint8_t body[wire::LEN_BLOB];
  size_t bl = wire::enc_blob(body, wire::F_REVEAL, sid_, nr_);
  memset(frames[0], 0, 31);
  lens[0] = (uint8_t)wire::ad_wrap(frames[0], body, bl);
  adv_.set(frames, lens, 1, wire::F_REVEAL, cfg_.reveal_burst_ms, cfg_.reveal_burst_ms, cfg_.adv_interval_ms, now);
  reveal_bursts_++;
}

void RemoteLink::onJobDone(uint32_t now) {
  if (rstate_ == R_KEYGEN) {
    memcpy(pkr_, job_.result, 32);
    x25519_job_wipe(job_);
    pair_commit(pkr_, nr_, commit_);
    rstate_ = R_HELLO;
    startHello(now);
  } else if (rstate_ == R_DH) {
    memcpy(shared_, job_.result, 32);
    x25519_job_wipe(job_);
    if (!pair_derive(shared_, th_, &keys_)) {
      failSession(Reason::BadPeerKey);
      return;
    }
    pair_confirm_tag(keys_.k_conf, true, th_, ctag_);
    pair_confirm_tag(keys_.k_conf, false, th_, ftag_);
    rstate_ = R_WAIT;
    if (pend_confirm_) {
      pend_confirm_ = false;
      verifyConfirm(pend_tag_, now);
    }
  }
}

void RemoteLink::tick(uint32_t now_ms) {
  last_now_ = now_ms;
  if (rstate_ == R_IDLE) return;
  uint32_t el = now_ms - start_ms_;
  if (el >= cfg_.pair_total_ms) {
    failSession(Reason::Timeout);
    return;
  }
  if (rstate_ == R_HELLO && el >= cfg_.hello_phase_ms) {
    failSession(Reason::NoResponse);
    return;
  }
  if ((rstate_ == R_KEYGEN || rstate_ == R_DH) && x25519_job_step(job_, cfg_.units_per_tick)) onJobDone(now_ms);
}

void RemoteLink::onAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len, uint32_t now_ms) {
  (void)mac6;
  (void)rssi;
  last_now_ = now_ms;
  if (rstate_ == R_IDLE || !payload || len == 0) return;
  const uint8_t* body;
  size_t blen;
  if (!wire::ad_find(payload, len, &body, &blen)) return;
  wire::Frame f;
  if (!wire::frame_parse(body, blen, &f)) return;
  if (memcmp(f.sid, sid_, 2) != 0) return;  // not our session (frames without sid never match here)
  switch (f.type) {
    case wire::F_ACCEPT: handleAccept(f, now_ms); break;
    case wire::F_CONFIRM: handleConfirm(f, now_ms); break;
    case wire::F_ABORT:
      if (rstate_ == R_HELLO || rstate_ == R_DH || rstate_ == R_WAIT) failSession(Reason::PeerAborted);
      break;
    default: break;
  }
}

void RemoteLink::handleAccept(const wire::Frame& f, uint32_t now) {
  if (rstate_ == R_HELLO) {
    memcpy(abuf_ + 16 * f.idx, f.data, 16);
    amask_ |= (uint8_t)(1u << f.idx);
    if (amask_ != 7) return;
    memcpy(pkm_, abuf_, 32);
    memcpy(nm_, abuf_ + 32, 16);
    Transcript t;
    memcpy(t.sid, sid_, 2);
    memcpy(t.pkr, pkr_, 32);
    memcpy(t.pkm, pkm_, 32);
    memcpy(t.nr, nr_, 16);
    memcpy(t.nm, nm_, 16);
    pair_transcript_hash(t, th_);
    pair_sas(th_, sas_);
    emit(RemoteEventType::SasReady, Reason::None, 0, sas_);
    startReveal(now);
    x25519_job_init(job_, sk_, pkm_);
    rstate_ = R_DH;
    return;
  }
  // Main is still sending ACCEPT => it may have missed our REVEAL: repeat it (bounded).
  if ((rstate_ == R_DH || rstate_ == R_WAIT) && reveal_bursts_ < cfg_.max_reveal_bursts && !adv_.active(now)) {
    startReveal(now);
  }
}

void RemoteLink::handleConfirm(const wire::Frame& f, uint32_t now) {
  if (rstate_ == R_DH) {
    pend_confirm_ = true;
    memcpy(pend_tag_, f.data, 16);
  } else if (rstate_ == R_WAIT) {
    verifyConfirm(f.data, now);
  }
}

void RemoteLink::verifyConfirm(const uint8_t tag[16], uint32_t now) {
  if (!ct_equal(tag, ctag_, 16)) return;  // wrong key => stay silent, wait for timeout
  uint64_t first = 1;
  if (!writeRecord(true, keys_.rid, keys_.k_auth, first)) {
    emit(RemoteEventType::StorageFault, Reason::StorageFail);
    failSession(Reason::StorageFail);
    return;
  }
  paired_ = true;
  memcpy(rid_, keys_.rid, 4);
  memcpy(key_, keys_.k_auth, 32);
  limit_ = first;
  next_ctr_ = first;
  uint8_t ftag[16];
  memcpy(ftag, ftag_, 16);
  endSession();
  uint8_t frames[3][31];
  uint8_t lens[3];
  uint8_t body[wire::LEN_BLOB];
  size_t bl = wire::enc_blob(body, wire::F_FINISH, sid_, ftag);
  memset(frames[0], 0, 31);
  lens[0] = (uint8_t)wire::ad_wrap(frames[0], body, bl);
  adv_.set(frames, lens, 1, wire::F_FINISH, cfg_.finish_burst_ms, cfg_.finish_burst_ms, cfg_.adv_interval_ms, now);
  emit(RemoteEventType::PairingDone);
}

bool RemoteLink::nextAdv(AdvOut& a, uint32_t now_ms) { return adv_.next(&a, now_ms); }

}  // namespace pcr
