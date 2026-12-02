// MainLink: main-unit side (scan for PRESS frames, host the pairing window).
#include <string.h>

#include "pc_remote.h"

namespace pcr {

namespace {
const uint8_t BASEPOINT[32] = {9};

uint32_t le32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
void put_le32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}
}  // namespace

MainLink::MainLink(Storage& st, RandomFn rng, const MainConfig& cfg)
    : st_(st), rng_(rng), cfg_(cfg), pair_rec_(st, "pcm_pair"),
      paired_(false), last_ctr_(0), unpair_dirty_(false), unpair_tries_(0), unpair_next_(0),
      ctr_dirty_(false), ctr_tries_(0), ctr_next_(0), last_now_(0), qh_(0), qn_(0), seq_(0), dup_valid_(false), dup_ctr_(0), pstate_(P_IDLE),
      win_start_(0), win_dur_(0), jobkind_(0), keygen_done_(false), hello_done_(false), rmask_(0),
      rlast_(0) {
  memset(rid_, 0, sizeof rid_);
  memset(kauth_, 0, sizeof kauth_);
  memset(&stats_, 0, sizeof stats_);
  memset(q_, 0, sizeof q_);
  for (int i = 0; i < G_COUNT; i++) {
    gate_set_[i] = false;
    gate_t_[i] = 0;
  }
  memset(sk_, 0, sizeof sk_);
  memset(pkm_, 0, sizeof pkm_);
  memset(nm_, 0, sizeof nm_);
  memset(&job_, 0, sizeof job_);
  memset(rsid_, 0, sizeof rsid_);
  memset(rbuf_, 0, sizeof rbuf_);
  memset(sid_, 0, sizeof sid_);
  memset(pkr_, 0, sizeof pkr_);
  memset(commit_, 0, sizeof commit_);
  memset(nr_, 0, sizeof nr_);
  memset(shared_, 0, sizeof shared_);
  memset(th_, 0, sizeof th_);
  memset(sas_, 0, sizeof sas_);
  memset(&keys_, 0, sizeof keys_);
  memset(ftag_, 0, sizeof ftag_);
}

MainLink::~MainLink() {
  secure_zero(kauth_, sizeof kauth_);
  endSession();
}

bool MainLink::begin() {
  bool ok = true;
  paired_ = false;
  last_ctr_ = 0;
  uint8_t p[SlotRecord::MAX_PAYLOAD];
  size_t n = 0;
  // ONE record holds key, rid and last accepted counter: the three can never disagree after a crash,
  // and losing both slots means "unpaired" (safe), never "counter reset" (replayable).
  if (pair_rec_.load(p, sizeof p, &n)) {
    if (n == 1 + 4 + 32 + 4) {
      if (p[0] == 1) {
        paired_ = true;
        memcpy(rid_, p + 1, 4);
        memcpy(kauth_, p + 5, 32);
        last_ctr_ = le32(p + 37);
      }
    } else {
      ok = false;
    }
  }
  secure_zero(p, sizeof p);
  return ok;
}

// ---- events -------------------------------------------------------------------------------

void MainLink::emit(EventType t, Reason r, uint32_t counter, bool persisted, const uint8_t* mac,
                    int8_t rssi, uint8_t stage, const char* sas) {
  if (qn_ == 16) {
    qh_ = (uint8_t)((qh_ + 1) & 15);
    qn_--;
    stats_.events_dropped++;
  }
  Event& e = q_[(qh_ + qn_) & 15];
  memset(&e, 0, sizeof e);
  e.type = t;
  e.reason = r;
  e.persisted = persisted;
  e.stage = stage;
  e.counter = counter;
  e.seq = ++seq_;
  e.at_ms = last_now_;
  e.rssi = rssi;
  if (mac) memcpy(e.mac, mac, 6);
  if (sas) memcpy(e.sas, sas, 7);
  qn_++;
}

bool MainLink::nextEvent(Event& e) {
  if (qn_ == 0) return false;
  e = q_[qh_];
  qh_ = (uint8_t)((qh_ + 1) & 15);
  qn_--;
  return true;
}

bool MainLink::gate(Gate g, uint32_t now) {
  uint32_t period = (g == G_HELLO) ? 5000 : (g == G_UNPAIRED ? 1000 : cfg_.event_gate_ms);
  if (!gate_set_[g] || (uint32_t)(now - gate_t_[g]) >= period) {
    gate_set_[g] = true;
    gate_t_[g] = now;
    return true;
  }
  return false;
}

// ---- persistence ----------------------------------------------------------------------------

bool MainLink::writePairRecord(bool paired, const uint8_t* rid, const uint8_t* key, uint32_t last_ctr) {
  uint8_t p[41];
  memset(p, 0, sizeof p);
  p[0] = paired ? 1 : 0;
  if (paired) {
    memcpy(p + 1, rid, 4);
    memcpy(p + 5, key, 32);
  }
  put_le32(p + 37, last_ctr);
  bool ok = pair_rec_.store(p, sizeof p);
  secure_zero(p, sizeof p);
  return ok;
}

bool MainLink::persistCounter() {
  bool ok = writePairRecord(true, rid_, kauth_, last_ctr_);
  if (!ok) stats_.storage_faults++;
  return ok;
}

bool MainLink::unpair() {
  if (!paired_) return true;
  paired_ = false;  // RAM first: revocation is effective immediately
  secure_zero(kauth_, sizeof kauth_);
  memset(rid_, 0, sizeof rid_);
  last_ctr_ = 0;
  dup_valid_ = false;
  ctr_dirty_ = false;
  bool ok = writePairRecord(false, 0, 0, 0);
  if (!ok) {
    stats_.storage_faults++;
    unpair_dirty_ = true;
    unpair_tries_ = 0;
    unpair_next_ = last_now_ + 1000;
  } else {
    unpair_dirty_ = false;
  }
  emit(EventType::Unpaired, Reason::None, 0, ok);
  return ok;
}

// ---- inbound adverts ------------------------------------------------------------------------

bool MainLink::expired(uint32_t now) const {
  return pstate_ != P_IDLE && (uint32_t)(now - win_start_) >= win_dur_;
}

void MainLink::onAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len,
                     uint32_t now_ms) {
  last_now_ = now_ms;
  if (!payload || len == 0) return;
  const uint8_t* body;
  size_t blen;
  if (!wire::ad_find(payload, len, &body, &blen)) return;
  stats_.frames_rx++;
  wire::Frame f;
  if (!wire::frame_parse(body, blen, &f)) {
    stats_.frames_bad++;
    return;
  }
  uint8_t zmac[6] = {0, 0, 0, 0, 0, 0};
  const uint8_t* mac = mac6 ? mac6 : zmac;
  if (expired(now_ms)) timeoutSession(now_ms);
  switch (f.type) {
    case wire::F_PRESS: handlePress(f, mac, rssi, now_ms); break;
    case wire::F_HELLO: handleHello(f, now_ms); break;
    case wire::F_REVEAL: handleReveal(f, now_ms); break;
    case wire::F_FINISH: handleFinish(f, now_ms); break;
    default: break;  // ACCEPT/CONFIRM are main->remote frames; ABORT from remote is not trusted
  }
}

void MainLink::handlePress(const wire::Frame& f, const uint8_t* mac, int8_t rssi, uint32_t now) {
  if (!paired_) {
    stats_.unpaired_rx++;
    if (gate(G_UNPAIRED, now)) emit(EventType::UnpairedRx, Reason::None, f.counter, false, mac, rssi);
    return;
  }
  if (!ct_equal(f.rid, rid_, 4)) {
    stats_.wrong_remote++;
    if (gate(G_WRONG, now)) emit(EventType::AuthRejected, Reason::WrongRemote, f.counter, false, mac, rssi);
    return;
  }
  uint8_t m[wire::MAC_LEN];
  press_mac(kauth_, f.rid, f.counter, m);
  if (!ct_equal(m, f.mac, wire::MAC_LEN)) {
    stats_.bad_mac++;
    if (gate(G_BADMAC, now)) emit(EventType::AuthRejected, Reason::BadMac, f.counter, false, mac, rssi);
    return;
  }
  // authentic from here on
  if (f.counter == last_ctr_ && f.counter != 0) {
    stats_.duplicates++;
    if (!dup_valid_ || dup_ctr_ != f.counter) {
      dup_valid_ = true;
      dup_ctr_ = f.counter;
      emit(EventType::Duplicate, Reason::None, f.counter, false, mac, rssi);
    }
    return;
  }
  if (f.counter == 0 || f.counter < last_ctr_) {
    stats_.replays++;
    if (gate(G_REPLAY, now)) emit(EventType::ReplayRejected, Reason::None, f.counter, false, mac, rssi);
    return;
  }
  last_ctr_ = f.counter;
  dup_valid_ = false;
  stats_.presses++;
  if (cfg_.persist_event_first) {
    emit(EventType::RemotePress, Reason::None, f.counter, false, mac, rssi);  // flash stays off the STOP path
    ctr_dirty_ = true;
    ctr_tries_ = 0;
    ctr_next_ = now;
    return;
  }
  bool ok = persistCounter();
  emit(EventType::RemotePress, Reason::None, f.counter, ok, mac, rssi);
  if (!ok) emit(EventType::StorageFault, Reason::CounterPersist, f.counter);
}

void MainLink::handleHello(const wire::Frame& f, uint32_t now) {
  if (pstate_ == P_IDLE) {
    stats_.hello_ignored++;
    if (gate(G_HELLO, now)) emit(EventType::HelloIgnored);
    return;
  }
  if (pstate_ == P_WINDOW && !hello_done_) {
    if (rmask_ && memcmp(rsid_, f.sid, 2) != 0) {
      stats_.busy++;
      if (gate(G_BUSY, now)) emit(EventType::PairingBusy);
      return;
    }
    if (!rmask_) memcpy(rsid_, f.sid, 2);
    memcpy(rbuf_ + 16 * f.idx, f.data, 16);
    rmask_ |= (uint8_t)(1u << f.idx);
    rlast_ = now;
    if (rmask_ == 7) {
      hello_done_ = true;
      memcpy(sid_, rsid_, 2);
      memcpy(pkr_, rbuf_, 32);
      memcpy(commit_, rbuf_ + 32, 16);
      if (keygen_done_) startAccepting(now);
    }
    return;
  }
  if (memcmp(sid_, f.sid, 2) == 0) return;  // repeat of the session we already hold
  stats_.busy++;
  if (gate(G_BUSY, now)) emit(EventType::PairingBusy);
}

void MainLink::startAccepting(uint32_t now) {
  pstate_ = P_ACCEPTING;
  uint8_t frames[3][31];
  uint8_t lens[3];
  uint8_t body[wire::LEN_FRAG];
  const uint8_t* parts[3] = {pkm_, pkm_ + 16, nm_};
  for (uint8_t i = 0; i < 3; i++) {
    size_t bl = wire::enc_frag(body, wire::F_ACCEPT, sid_, i, parts[i]);
    memset(frames[i], 0, 31);
    lens[i] = (uint8_t)wire::ad_wrap(frames[i], body, bl);
  }
  uint32_t rem = pairingRemainingMs(now);
  uint32_t total = cfg_.accept_burst_ms < rem ? cfg_.accept_burst_ms : rem;
  adv_.set(frames, lens, 3, wire::F_ACCEPT, cfg_.frag_slot_ms, total, cfg_.adv_interval_ms, now);
}

void MainLink::handleReveal(const wire::Frame& f, uint32_t now) {
  if (pstate_ != P_ACCEPTING || memcmp(f.sid, sid_, 2) != 0) return;
  uint8_t c[16];
  pair_commit(pkr_, f.data, c);
  if (!ct_equal(c, commit_, 16)) {
    stats_.bad_reveal++;  // wrong opening of the commitment: ignored, cannot help an attacker
    return;
  }
  memcpy(nr_, f.data, 16);
  adv_.off();
  x25519_job_init(job_, sk_, pkr_);
  jobkind_ = 2;
  pstate_ = P_DH;
  (void)now;
}

void MainLink::onJobDone(uint32_t now) {
  if (jobkind_ == 1) {
    memcpy(pkm_, job_.result, 32);
    keygen_done_ = true;
    jobkind_ = 0;
    x25519_job_wipe(job_);
    if (hello_done_ && pstate_ == P_WINDOW) startAccepting(now);
  } else if (jobkind_ == 2) {
    memcpy(shared_, job_.result, 32);
    jobkind_ = 0;
    x25519_job_wipe(job_);
    Transcript t;
    memcpy(t.sid, sid_, 2);
    memcpy(t.pkr, pkr_, 32);
    memcpy(t.pkm, pkm_, 32);
    memcpy(t.nr, nr_, 16);
    memcpy(t.nm, nm_, 16);
    pair_transcript_hash(t, th_);
    pair_sas(th_, sas_);
    if (is_all_zero(shared_, 32)) {
      failSession(Reason::BadPeerKey, true, now);
      return;
    }
    pstate_ = P_SAS;
    emit(EventType::SasReady, Reason::None, 0, false, 0, 0, 0, sas_);
  }
}

void MainLink::confirmPairing(bool accept, uint32_t now_ms) {
  last_now_ = now_ms;
  if (expired(now_ms)) {
    timeoutSession(now_ms);
    return;
  }
  if (pstate_ != P_SAS) return;
  if (!accept) {
    failSession(Reason::UserRejected, true, now_ms);
    return;
  }
  if (!pair_derive(shared_, th_, &keys_)) {
    failSession(Reason::BadPeerKey, true, now_ms);
    return;
  }
  uint8_t ctag[16];
  pair_confirm_tag(keys_.k_conf, true, th_, ctag);
  pair_confirm_tag(keys_.k_conf, false, th_, ftag_);
  // From here on only the remote's FINISH is awaited: bound that wait (shortens a long window too).
  win_start_ = now_ms;
  win_dur_ = cfg_.finish_wait_ms;
  pstate_ = P_CONFIRM;
  uint8_t frames[3][31];
  uint8_t lens[3];
  uint8_t body[wire::LEN_BLOB];
  size_t bl = wire::enc_blob(body, wire::F_CONFIRM, sid_, ctag);
  memset(frames[0], 0, 31);
  lens[0] = (uint8_t)wire::ad_wrap(frames[0], body, bl);
  uint32_t rem = pairingRemainingMs(now_ms);
  uint32_t total = cfg_.confirm_burst_ms < rem ? cfg_.confirm_burst_ms : rem;
  adv_.set(frames, lens, 1, wire::F_CONFIRM, total, total, cfg_.adv_interval_ms, now_ms);
}

void MainLink::handleFinish(const wire::Frame& f, uint32_t now) {
  if (pstate_ != P_CONFIRM || memcmp(f.sid, sid_, 2) != 0) return;
  if (!ct_equal(f.data, ftag_, 16)) {
    stats_.bad_finish++;
    return;
  }
  if (!writePairRecord(true, keys_.rid, keys_.k_auth, 0)) {
    stats_.storage_faults++;
    emit(EventType::StorageFault, Reason::StorageFail);
    failSession(Reason::StorageFail, false, now);
    return;
  }
  paired_ = true;
  memcpy(rid_, keys_.rid, 4);
  memcpy(kauth_, keys_.k_auth, 32);
  last_ctr_ = 0;
  dup_valid_ = false;
  unpair_dirty_ = false;
  ctr_dirty_ = false;
  stats_.pair_ok++;
  emit(EventType::PairingDone, Reason::None, 0, true);
  endSession();
  adv_.off();
}

// ---- session control --------------------------------------------------------------------------

bool MainLink::openPairingWindow(uint32_t now_ms, uint32_t duration_ms) {
  last_now_ = now_ms;
  if (pstate_ != P_IDLE) {
    if (expired(now_ms)) timeoutSession(now_ms);
    else return false;  // one pairing at a time
  }
  if (duration_ms < cfg_.min_window_ms) duration_ms = cfg_.min_window_ms;
  if (duration_ms > cfg_.max_window_ms) duration_ms = cfg_.max_window_ms;
  if (!rng_(sk_, 32) || !rng_(nm_, 16)) {
    secure_zero(sk_, sizeof sk_);
    stats_.pair_fail++;
    emit(EventType::PairingFailed, Reason::RngFail);
    return false;
  }
  adv_.off();
  pstate_ = P_WINDOW;
  win_start_ = now_ms;
  win_dur_ = duration_ms;
  keygen_done_ = false;
  hello_done_ = false;
  rmask_ = 0;
  memset(sid_, 0, sizeof sid_);
  memset(sas_, 0, sizeof sas_);
  x25519_job_init(job_, sk_, BASEPOINT);
  jobkind_ = 1;
  emit(EventType::PairingOpened);
  return true;
}

uint32_t MainLink::pairingRemainingMs(uint32_t now_ms) const {
  if (pstate_ == P_IDLE) return 0;
  uint32_t el = now_ms - win_start_;
  return el >= win_dur_ ? 0 : win_dur_ - el;
}

void MainLink::cancelPairing() {
  if (pstate_ == P_IDLE) return;
  failSession(Reason::Cancelled, true, last_now_);
}

void MainLink::endSession() {
  secure_zero(sk_, sizeof sk_);
  secure_zero(shared_, sizeof shared_);
  secure_zero(&keys_, sizeof keys_);
  secure_zero(ftag_, sizeof ftag_);
  x25519_job_wipe(job_);
  jobkind_ = 0;
  pstate_ = P_IDLE;
  hello_done_ = false;
  keygen_done_ = false;
  rmask_ = 0;
  memset(sas_, 0, sizeof sas_);
}

void MainLink::failSession(Reason r, bool abort_hint, uint32_t now) {
  bool have = hello_done_;
  uint8_t sid[2];
  memcpy(sid, sid_, 2);
  stats_.pair_fail++;
  emit(EventType::PairingFailed, r);
  endSession();
  adv_.off();
  if (abort_hint && have) {
    uint8_t frames[3][31];
    uint8_t lens[3];
    uint8_t body[wire::LEN_ABORT];
    size_t bl = wire::enc_abort(body, sid, (uint8_t)r);
    memset(frames[0], 0, 31);
    lens[0] = (uint8_t)wire::ad_wrap(frames[0], body, bl);
    adv_.set(frames, lens, 1, wire::F_ABORT, 1500, 1500, cfg_.adv_interval_ms, now);
  }
}

void MainLink::timeoutSession(uint32_t now) {
  (void)now;
  uint8_t stage = 0;
  switch (pstate_) {
    case P_WINDOW: stage = 0; break;
    case P_ACCEPTING: stage = 1; break;
    case P_DH: stage = 2; break;
    case P_SAS: stage = 3; break;
    case P_CONFIRM: stage = 4; break;
    default: break;
  }
  stats_.pair_fail++;
  emit(EventType::PairingTimeout, Reason::Timeout, 0, false, 0, 0, stage);
  endSession();
  adv_.off();
}

// ---- tick / adv --------------------------------------------------------------------------------

void MainLink::tick(uint32_t now_ms) {
  last_now_ = now_ms;
  if (unpair_dirty_ && (int32_t)(now_ms - unpair_next_) >= 0) {
    if (writePairRecord(false, 0, 0, 0)) {
      unpair_dirty_ = false;
    } else if (++unpair_tries_ >= cfg_.unpair_retries) {
      unpair_dirty_ = false;
      emit(EventType::StorageFault, Reason::UnpairPersist);
    } else {
      unpair_next_ = now_ms + 1000;
    }
  }
  if (ctr_dirty_ && (int32_t)(now_ms - ctr_next_) >= 0) {
    if (persistCounter()) {
      ctr_dirty_ = false;
    } else if (++ctr_tries_ >= cfg_.unpair_retries) {
      ctr_dirty_ = false;
      emit(EventType::StorageFault, Reason::CounterPersist, last_ctr_);
    } else {
      ctr_next_ = now_ms + 200;
    }
  }
  if (pstate_ == P_IDLE) return;
  if (expired(now_ms)) {
    timeoutSession(now_ms);
    return;
  }
  if (pstate_ == P_WINDOW && !hello_done_ && rmask_ && (uint32_t)(now_ms - rlast_) >= cfg_.reasm_stale_ms) rmask_ = 0;
  if (jobkind_ && x25519_job_step(job_, cfg_.units_per_tick)) onJobDone(now_ms);
}

bool MainLink::nextAdv(AdvOut& a, uint32_t now_ms) { return adv_.next(&a, now_ms); }

}  // namespace pcr
