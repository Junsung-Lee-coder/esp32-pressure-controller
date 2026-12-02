// pc_radio_arb.h -- R322 shared 802.11 radio arbitration (portable, host-tested).
//
// One radio, three possible users: the opt-in ESP-NOW remote receiver (persisted opt-in, default OFF), a pairing window
// (receiver up only for the window when the opt-in is OFF) and the one-shot Wi-Fi OTA STA session. Rules:
//   * nothing starts at boot unless the user persisted the opt-in AND a key exists; boot never pairs and never writes;
//   * the persisted flag is written BEFORE the radio is touched (enable) and the radio stops only after OFF is saved (disable);
//   * OTA pauses a running receiver (RemoteMode::PausedForOta) and restores the EXACT pre-OTA parameters (channel 6,
//     peer, paired) on latest / error / installed, before the one reboot (next boot follows the persisted opt-in).
//     OTA never changes the persisted opt-in and never starts an unrequested receiver or pairing;
//   * OTA never preempts an open pairing window; enable / disable / pairing are Busy during OTA.
//   * BASE-CACHED REMOTE OTA: a remote-firmware transfer armed inside a pairing window (fwHold) keeps the receiver up
//     past the window close; the window's pairEnd is deferred and applied exactly once at fwEnd. OTA, enable and
//     disable are Busy while the transfer holds the radio.
// No actuator path exists here: the arbiter only switches the receiver.
#pragma once
#include <stdint.h>
#include <string.h>
#include "pc_conn.h"

namespace pcradio {

struct RxParams { uint8_t channel; uint8_t peer[6]; bool paired; };

class Hw {
 public:
  virtual ~Hw() {}
  virtual bool rxStart(const RxParams& p) = 0;   // Wi-Fi STA (no association) on p.channel + esp_now + known peer
  virtual void rxStop() = 0;                     // esp_now_deinit + Wi-Fi OFF
  virtual bool saveOptIn(bool on) = 0;           // private Preferences flag (not core NVS)
};

class Arbiter {
 public:
  explicit Arbiter(Hw& hw) : hw_(hw) {}

  void boot(bool opt_in, bool key_present, const RxParams& p) {
    opt_in_ = opt_in; key_ = key_present; params_ = p; err_ = false;
    if (opt_in_ && key_) start();
  }
  pc::ConnResult enable(bool key_present, const RxParams& p) {
    if (ota_ || fw_) return pc::ConnResult::Busy;
    key_ = key_present;
    if (!key_) return pc::ConnResult::NoKey;
    if (opt_in_ && on_) return pc::ConnResult::Ok;
    if (!opt_in_) { if (!hw_.saveOptIn(true)) return pc::ConnResult::Refused; opt_in_ = true; }
    params_ = p;
    return start() ? pc::ConnResult::Ok : pc::ConnResult::Refused;
  }
  pc::ConnResult disable() {
    if (ota_ || fw_) return pc::ConnResult::Busy;
    if (opt_in_) { if (!hw_.saveOptIn(false)) return pc::ConnResult::Refused; opt_in_ = false; }
    pair_ = false; temp_ = false; err_ = false;
    if (on_) { hw_.rxStop(); on_ = false; }
    return pc::ConnResult::Ok;
  }
  pc::ConnResult pairBegin(bool key_present, const RxParams& p, bool enrollment = false) {
    if (ota_) return pc::ConnResult::Busy;
    key_ = key_present;
    if (!key_ && !enrollment) return pc::ConnResult::NoKey;
    if (pair_) return pc::ConnResult::Ok;
    if (!on_) {
      params_ = p;
      if (!start()) return pc::ConnResult::Refused;
      temp_ = !opt_in_;
    }
    pair_ = true;
    return pc::ConnResult::Ok;
  }
  // The App's window closed: paired = a new peer was accepted (persist the opt-in), else cancel / timeout.
  void pairEnd(bool paired) {
    if (!pair_) return;
    if (fw_) { end_paired_ = end_pending_ ? (end_paired_ || paired) : paired; end_pending_ = true; return; }   // the transfer still owns the receiver; once paired stays paired
    pair_ = false;
    if (temp_) {
      temp_ = false;
      if (paired) { if (hw_.saveOptIn(true)) opt_in_ = true; else { hw_.rxStop(); on_ = false; } }   // unsaved: not on behind the user's back
      else { hw_.rxStop(); on_ = false; }
    } else if (paired && !opt_in_) {
      if (hw_.saveOptIn(true)) opt_in_ = true;
    }
    if (!paired && !key_ && on_) { hw_.rxStop(); on_ = false; }
  }
  bool closing() const { return end_pending_; }   // the window's close is deferred behind a transfer
  void peerChanged(const RxParams& p) { params_ = p; }   // pairing / unpair updated the stored peer
  // Keyless opt-in waits silently between explicit enrollment windows.
  void credentials(bool key_present, const RxParams& p) {
    key_ = key_present; params_ = p;
    if (!key_ && !pair_ && on_) { hw_.rxStop(); on_ = false; }
  }
  bool fwHold() {
    if (fw_ || ota_ || !pair_ || !on_) return false;
    fw_ = true; end_pending_ = false; end_paired_ = false;
    return true;
  }
  void fwEnd() {
    if (!fw_) return;
    fw_ = false;
    if (end_pending_) { end_pending_ = false; pairEnd(end_paired_); }
  }
  bool otaBegin() {
    if (ota_ || pair_ || fw_) return false;
    ota_ = true; resume_ = on_;
    if (on_) { hw_.rxStop(); on_ = false; }
    return true;
  }
  void otaEnd(bool rebooting) {
    if (!ota_) return;
    ota_ = false;
    const bool r = resume_; resume_ = false;
    (void)rebooting; // installed also restores the receiver; only OTA STA/services must be OFF before reboot
    if (!r) return;
    start();
  }

  pc::RemoteMode mode() const {
    if (ota_ && resume_) return pc::RemoteMode::PausedForOta;
    if (on_) return pc::RemoteMode::Listening;
    if (err_) return pc::RemoteMode::Error;
    if (opt_in_ && !key_) return pc::RemoteMode::NoKey;
    return pc::RemoteMode::Off;
  }
  bool optIn() const { return opt_in_; }
  bool pairing() const { return pair_; }
  bool ota() const { return ota_; }
  bool fw() const { return fw_; }
  bool rxOn() const { return on_; }

 private:
  bool start() {
    err_ = false;
    if (hw_.rxStart(params_)) { on_ = true; return true; }
    on_ = false; err_ = true; return false;
  }
  Hw& hw_;
  RxParams params_ = RxParams();
  bool opt_in_ = false, key_ = false, on_ = false, err_ = false, pair_ = false, temp_ = false, ota_ = false, resume_ = false;
  bool fw_ = false, end_pending_ = false, end_paired_ = false;
};

}  // namespace pcradio
