// pc_remote: portable BLE-remote protocol core (pure C++11, no Arduino/ESP headers, no dynamic
// allocation). The SAME source runs on the ESP32 main unit (MainLink) and on the XIAO ESP32S3
// remote (RemoteLink). See docs/PROTOCOL.md and docs/SECURITY.md.
//
// Threading: NOT thread-safe. Call every method of one link object from the same task (if the
// BLE host calls back from its own task, queue the adverts and call onAdv() from the loop task).
// Time: every call that needs time takes an explicit uint32 now_ms (wrap-safe).
//
// The core never actuates anything. RemotePress is a *request event*; the main firmware decides
// (READY+armed -> start request, RUNNING -> stop request) and STOP always has precedence there.
#ifndef PC_REMOTE_H
#define PC_REMOTE_H

#include <stddef.h>
#include <stdint.h>

#include "pcr_button.h"
#include "pcr_crypto.h"
#include "pcr_pair.h"
#include "pcr_store.h"
#include "pcr_wire.h"
#include "pcr_x25519.h"

namespace pcr {

// Fill buf with len cryptographically secure random bytes; return false on failure.
// ESP32: wrap esp_fill_random() (true randomness needs the BT/WiFi radio enabled).
typedef bool (*RandomFn)(uint8_t* buf, size_t len);

// One advertisement "slot": advertise `data` (legacy ADV_NONCONN_IND payload, scan response unused
// in protocol v1) every interval_ms for duration_ms, then call nextAdv() again.
struct AdvOut {
  uint8_t data[31];
  uint8_t len;
  uint8_t scanrsp[31];
  uint8_t scanrsp_len;  // always 0 in protocol v1
  uint16_t interval_ms;
  uint32_t duration_ms;
  uint8_t kind;  // wire::FrameType of the frame in data
};

// Internal: finite advertisement schedule shared by both links.
class AdvSchedule {
 public:
  AdvSchedule() : n_(0), active_(false) {}
  void off() { active_ = false; }
  // frames: n pre-built AD payloads (<=3). Cycle through them, slot_ms each, for total_ms overall.
  void set(const uint8_t frames[][31], const uint8_t* lens, uint8_t n, uint8_t kind,
           uint32_t slot_ms, uint32_t total_ms, uint16_t interval_ms, uint32_t now_ms);
  bool next(AdvOut* out, uint32_t now_ms);
  bool active(uint32_t now_ms) const;

 private:
  uint8_t f_[3][31];
  uint8_t l_[3];
  uint8_t n_;
  uint8_t kind_;
  bool active_;
  uint32_t slot_ms_, total_ms_, start_, slot_start_, slot_len_;
  uint16_t interval_;
  uint8_t next_idx_;
  bool slot_live_;
};

// ---------------------------------------------------------------------------------------------
// Main-unit side
// ---------------------------------------------------------------------------------------------

enum class EventType : uint8_t {
  None = 0,
  PairingOpened,   // window opened (user action)
  SasReady,        // Event.sas holds the 6-digit code; UI must show it and ask 맞음/아님
  PairingDone,     // remote enrolled (both sides hold the key)
  PairingFailed,   // Event.reason
  PairingTimeout,  // window / session deadline passed
  Unpaired,        // unpair() executed (Event.persisted tells whether flash was updated)
  RemotePress,     // authenticated, fresh PRESS_SHORT: Event.counter; REQUEST only, never actuation
  ReplayRejected,  // authentic frame but counter < last accepted (or counter 0)
  AuthRejected,    // Event.reason = BadMac | WrongRemote
  Duplicate,       // authentic frame, counter == last accepted (burst repeat; reported once)
  UnpairedRx,      // PRESS frame received while main has no paired remote
  PairingBusy,     // second pairing attempt ignored while one is pending
  HelloIgnored,    // pairing hello heard while no window is open (hint only; never pairs)
  StorageFault     // persistent write failed (Event.reason says what)
};

enum class Reason : uint8_t {
  None = 0,
  UserRejected,
  Cancelled,
  CommitMismatch,
  BadPeerKey,
  ConfirmBad,
  StorageFail,
  RngFail,
  Timeout,
  PeerAborted,
  BadMac,
  WrongRemote,
  NoResponse,
  CounterExhausted,
  UnpairPersist,
  CounterPersist
};

struct Event {
  EventType type;
  Reason reason;
  bool persisted;    // RemotePress: counter durably stored; Unpaired: record durably erased
  uint8_t stage;     // PairingTimeout: 0 waiting hello, 1 accepting, 2 dh, 3 sas, 4 confirm
  uint32_t counter;  // RemotePress / Duplicate / ReplayRejected: frame counter
  uint32_t seq;      // strictly increasing across ALL events (ordering for UI counters)
  uint32_t at_ms;    // now_ms of the call that produced the event
  int8_t rssi;
  uint8_t mac[6];    // advertiser address of the triggering advert (diagnostic only)
  char sas[8];       // SasReady: "123456"
};

struct MainStats {
  uint32_t frames_rx, frames_bad;  // adverts carrying our CID / failing strict parse
  uint32_t presses, duplicates, replays, bad_mac, wrong_remote, unpaired_rx;
  uint32_t hello_ignored, busy, bad_reveal, bad_finish;
  uint32_t pair_ok, pair_fail, storage_faults, events_dropped;
};

struct MainConfig {
  uint32_t min_window_ms, max_window_ms;
  uint32_t accept_burst_ms;  // max time ACCEPT fragments are broadcast
  uint32_t confirm_burst_ms; // max time CONFIRM is broadcast
  uint32_t finish_wait_ms;   // after user accepts: FINISH must arrive within this (deadline reset)
  uint32_t frag_slot_ms;
  uint16_t adv_interval_ms;
  uint32_t reasm_stale_ms;   // abandon a half-received HELLO after this long without fragments
  uint32_t event_gate_ms;    // min spacing of reject-type events
  uint32_t units_per_tick;   // x25519 work units per tick() (see X25519Job)
  uint8_t unpair_retries;    // also the retry budget of a deferred counter write
  // false (default): the counter is written to flash BEFORE RemotePress is queued (strict replay protection,
  //                  latency = one NVS write inside onAdv()).
  // true : RemotePress is queued first (persisted=false) and the write happens in the next tick() calls
  //        (keeps flash out of the STOP path; a power cut inside that few-ms window can lose one counter).
  bool persist_event_first;
  MainConfig()
      : min_window_ms(5000), max_window_ms(300000), accept_burst_ms(20000), confirm_burst_ms(8000),
        finish_wait_ms(10000), frag_slot_ms(300), adv_interval_ms(50), reasm_stale_ms(3000),
        event_gate_ms(250), units_per_tick(20), unpair_retries(5), persist_event_first(false) {}
};

class MainLink {
 public:
  MainLink(Storage& st, RandomFn rng, const MainConfig& cfg = MainConfig());
  ~MainLink();

  // Loads the pairing record + last accepted counter. Starts nothing, emits no event.
  bool begin();

  // Feed every received legacy advert (adv data, optionally followed by scan-response bytes).
  // Cheap: HMAC verification of a PRESS frame only; no key agreement happens here.
  void onAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len, uint32_t now_ms);

  // Bounded work per call (timeouts, <= units_per_tick of X25519, persist retries).
  void tick(uint32_t now_ms);

  // User opened the pairing window on the main UI. false if a window/session is already open.
  bool openPairingWindow(uint32_t now_ms, uint32_t duration_ms);
  // User pressed 맞음 (accept) / 아님 after comparing the SAS. Only valid in the SAS state.
  void confirmPairing(bool accept, uint32_t now_ms);
  void cancelPairing();
  // Revoke the paired remote NOW (RAM first). Returns true if flash was updated; on false a
  // bounded retry runs from tick() and a StorageFault event is raised if it keeps failing.
  bool unpair();

  bool paired() const { return paired_; }
  bool pairingOpen() const { return pstate_ != P_IDLE; }
  bool sasPending() const { return pstate_ == P_SAS; }
  const char* sas() const { return sas_; }
  uint32_t pairingRemainingMs(uint32_t now_ms) const;
  uint32_t lastAcceptedCounter() const { return last_ctr_; }
  const uint8_t* remoteId() const { return rid_; }

  bool nextEvent(Event& e);
  // Main-unit adverts (pairing response). Returns true when a NEW slot must be started.
  bool nextAdv(AdvOut& a, uint32_t now_ms);
  bool advActive(uint32_t now_ms) const { return adv_.active(now_ms); }  // false => radio silent
  // Scanning is only needed while paired or while a pairing window is open.
  bool wantScan() const { return paired_ || pstate_ != P_IDLE; }
  const MainStats& stats() const { return stats_; }

 private:
  enum PState : uint8_t { P_IDLE = 0, P_WINDOW, P_ACCEPTING, P_DH, P_SAS, P_CONFIRM };
  enum Gate : uint8_t { G_WRONG, G_BADMAC, G_REPLAY, G_UNPAIRED, G_HELLO, G_BUSY, G_COUNT };

  void emit(EventType t, Reason r = Reason::None, uint32_t counter = 0, bool persisted = false,
            const uint8_t* mac = 0, int8_t rssi = 0, uint8_t stage = 0, const char* sas = 0);
  bool gate(Gate g, uint32_t now);
  void handlePress(const wire::Frame& f, const uint8_t* mac, int8_t rssi, uint32_t now);
  void handleHello(const wire::Frame& f, uint32_t now);
  void handleReveal(const wire::Frame& f, uint32_t now);
  void handleFinish(const wire::Frame& f, uint32_t now);
  void startAccepting(uint32_t now);
  void onJobDone(uint32_t now);
  void failSession(Reason r, bool abort_hint, uint32_t now);
  void timeoutSession(uint32_t now);
  void endSession();
  bool persistCounter();
  bool writePairRecord(bool paired, const uint8_t* rid, const uint8_t* key, uint32_t last_ctr);
  bool expired(uint32_t now) const;

  Storage& st_;
  RandomFn rng_;
  MainConfig cfg_;
  SlotRecord pair_rec_;  // key + rid + last accepted counter in ONE crash-safe record

  bool paired_;
  uint8_t rid_[4];
  uint8_t kauth_[32];
  uint32_t last_ctr_;
  bool unpair_dirty_;
  uint8_t unpair_tries_;
  uint32_t unpair_next_;
  bool ctr_dirty_;
  uint8_t ctr_tries_;
  uint32_t ctr_next_;
  uint32_t last_now_;

  Event q_[16];
  uint8_t qh_, qn_;
  uint32_t seq_;
  MainStats stats_;
  bool gate_set_[G_COUNT];
  uint32_t gate_t_[G_COUNT];
  bool dup_valid_;
  uint32_t dup_ctr_;

  PState pstate_;
  uint32_t win_start_, win_dur_;
  uint8_t sk_[32], pkm_[32], nm_[16];
  X25519Job job_;
  uint8_t jobkind_;  // 0 none, 1 keygen, 2 dh
  bool keygen_done_;
  bool hello_done_;
  uint8_t rsid_[2], rbuf_[48], rmask_;
  uint32_t rlast_;
  uint8_t sid_[2], pkr_[32], commit_[16], nr_[16];
  uint8_t shared_[32], th_[32];
  char sas_[8];
  SessionKeys keys_;
  uint8_t ftag_[16];
  AdvSchedule adv_;
};

// ---------------------------------------------------------------------------------------------
// Remote side (XIAO ESP32S3 firmware and the Linux test tool's C++ twin)
// ---------------------------------------------------------------------------------------------

enum class RemoteEventType : uint8_t {
  None = 0,
  PressSent,         // a PRESS burst was scheduled with Event.counter
  NotPaired,         // short press ignored: no pairing record
  Busy,              // short press ignored: pairing session in progress
  PairingStarted,    // long-press accepted, hello burst scheduled
  SasReady,          // show/blink/print Event.sas; user compares with the main unit's screen
  PairingDone,       // key stored
  PairingFailed,     // Event.reason
  Unpaired,
  StorageFault,
  CounterExhausted   // 2^32-1 counters used: re-pair required
};

struct RemoteEvent {
  RemoteEventType type;
  Reason reason;
  uint32_t counter;
  uint32_t seq;
  uint32_t at_ms;
  char sas[8];
};

struct RemoteConfig {
  uint32_t press_burst_ms;   // radio-on time for one press (same counter repeated)
  uint16_t adv_interval_ms;
  uint32_t frag_slot_ms;
  uint32_t hello_phase_ms;   // give up if no ACCEPT arrives within this
  uint32_t pair_total_ms;    // hard bound of a whole pairing session
  uint32_t reveal_burst_ms;
  uint32_t finish_burst_ms;
  uint8_t max_reveal_bursts;
  uint32_t counter_block;    // counters reserved (and persisted) ahead of use
  uint32_t units_per_tick;
  RemoteConfig()
      : press_burst_ms(1500), adv_interval_ms(50), frag_slot_ms(300), hello_phase_ms(20000),
        pair_total_ms(60000), reveal_burst_ms(8000), finish_burst_ms(8000), max_reveal_bursts(3),
        counter_block(8), units_per_tick(20) {}
};

class RemoteLink {
 public:
  RemoteLink(Storage& st, RandomFn rng, const RemoteConfig& cfg = RemoteConfig());
  ~RemoteLink();

  // Loads the record. Uses no counter, writes nothing, starts no radio activity.
  bool begin();

  // Gesture entry points (use pcr::Button / PinButton for debounce + long press detection).
  bool pressShort(uint32_t now_ms);     // schedule one authenticated PRESS burst
  bool startPairing(uint32_t now_ms);   // long press: hello burst + scan for the main unit's reply
  void cancel();                        // abort a pairing session silently
  bool unpairLocal();                   // forget the key (true if flash updated)

  void tick(uint32_t now_ms);
  void onAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len, uint32_t now_ms);
  bool nextAdv(AdvOut& a, uint32_t now_ms);
  bool advActive(uint32_t now_ms) const { return adv_.active(now_ms); }
  bool wantScan() const { return rstate_ == R_HELLO || rstate_ == R_DH || rstate_ == R_WAIT; }
  bool busy() const { return rstate_ != R_IDLE; }                 // pairing session running
  bool idle(uint32_t now_ms) const { return rstate_ == R_IDLE && !adv_.active(now_ms); }

  bool paired() const { return paired_; }
  const char* sas() const { return sas_; }
  const uint8_t* remoteId() const { return rid_; }
  uint64_t reservedUntil() const { return limit_; }  // persisted exclusive upper bound
  uint64_t nextCounter() const { return next_ctr_; }

  bool nextEvent(RemoteEvent& e);

 private:
  enum RState : uint8_t { R_IDLE = 0, R_KEYGEN, R_HELLO, R_DH, R_WAIT };

  void emit(RemoteEventType t, Reason r = Reason::None, uint32_t counter = 0, const char* sas = 0);
  bool reserve();
  bool writeRecord(bool paired, const uint8_t* rid, const uint8_t* key, uint64_t reserved_until);
  void onJobDone(uint32_t now);
  void startHello(uint32_t now);
  void startReveal(uint32_t now);
  void handleAccept(const wire::Frame& f, uint32_t now);
  void handleConfirm(const wire::Frame& f, uint32_t now);
  void verifyConfirm(const uint8_t tag[16], uint32_t now);
  void failSession(Reason r);
  void endSession();

  Storage& st_;
  RandomFn rng_;
  RemoteConfig cfg_;
  SlotRecord rec_;

  bool paired_;
  uint8_t rid_[4];
  uint8_t key_[32];
  uint64_t limit_;     // persisted: first counter that may NOT have been used yet
  uint64_t next_ctr_;  // RAM: next counter to use (>= limit_ at boot, < limit_ while block active)
  uint32_t last_now_;

  RemoteEvent q_[8];
  uint8_t qh_, qn_;
  uint32_t seq_;

  RState rstate_;
  uint32_t start_ms_;
  uint8_t sid_[2], sk_[32], pkr_[32], nr_[16], commit_[16];
  X25519Job job_;
  uint8_t abuf_[48], amask_;
  uint8_t pkm_[32], nm_[16];
  uint8_t shared_[32], th_[32];
  char sas_[8];
  SessionKeys keys_;
  uint8_t ctag_[16], ftag_[16];
  bool pend_confirm_;
  uint8_t pend_tag_[16];
  uint8_t reveal_bursts_;
  AdvSchedule adv_;
};

}  // namespace pcr

#endif
