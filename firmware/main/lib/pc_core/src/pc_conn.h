// pc_conn.h -- R322 interface I0: the "연결" (Connection) menu contract between the UI (pc_ui), the App (pc_core)
// and the native radio owner (src/). Integrator contract; append-only numbering.
//  * Wi-Fi is OTA-only and one-shot: OFF by default and after every boot. An explicit user "업데이트 확인" while
//    Stopped (never auto-stopping a local RUN) opens ONE check/update epoch against the configured GitHub Releases
//    feed and ALWAYS ends OFF: already latest -> OFF; new verified image installed -> OFF, then one reboot (boots OFF);
//    any failure -> honest error, OFF. Nothing persists an "enabled" flag; there is no automatic retry.
//  * The ESP-NOW remote receiver is a separate, explicit, persisted opt-in. OTA pauses it and restores the exact
//    pre-OTA receiver state afterwards; OTA never kills a paired receiver nor starts an unrequested radio/pairing.
//  * Secrets (Wi-Fi PSK, keys) never cross this view; SSID is shown, PSK only as set/unset.
#pragma once
#include <stdint.h>
#include <stddef.h>
namespace pc {
enum class OtaPhase : uint8_t { Off = 0, Connecting, Checking, Downloading, Verifying, Installing, Rebooting,
  ResultLatest, ResultError, ResultInstalled,    // Result* are display latches: the radio is already OFF
  RemoteFetching };                              // (appended) same Wi-Fi session: caching remote firmware on SD
enum class OtaError : uint8_t { None = 0, NotStopped, NoCredentials, NoFeedConfigured, WifiConnect, Tls, Http,
  RateLimited, NoRelease, BadManifest, WrongBoard, WrongChannel, NotNewer, Size, Hash, Signature, Image, Flash,
  Cancelled, Busy, Internal, Timeout, Redirect, Truncated,
  Storage };   // (appended) remote-image SD cache write/publish failed
enum class RemoteMode : uint8_t { Off = 0, Listening, PausedForOta, Error, NoKey };
// BASE-CACHED REMOTE OTA. Remote-image cache result of the last Wi-Fi check (summary over all published profiles).
enum class RfwFetch : uint8_t { NotRun = 0, Updated, Cached, NoAsset, NoStorage, Error };
// Pairing-time transfer of the cached remote image over the paired ESP-NOW link (radio OFF after every outcome).
enum class RfwXfer : uint8_t { Idle = 0, Sending, Done, Failed };
struct ConnView {
  uint32_t seq = 0;                       // advances on every change (UI redraw trigger)
  OtaPhase ota = OtaPhase::Off;
  OtaError ota_err = OtaError::None;
  uint8_t ota_pct = 0;                    // 0..100 while Downloading
  char cur_ver[24] = {0};                 // running firmware version label
  char new_ver[24] = {0};                 // offered/installed version label (empty if none)
  bool feed_configured = false;           // a GitHub Releases feed is compiled in (single injection point)
  bool wifi_ssid_set = false, wifi_psk_set = false;
  char ssid_shown[33] = {0};              // SSID is not secret; the PSK is never exposed
  bool remote_enabled = false;            // explicit persisted opt-in of the ESP-NOW receiver
  RemoteMode remote = RemoteMode::Off;
  bool remote_key_present = false, remote_paired = false, pairing = false;
  uint16_t pair_left_s = 0;
  // ---- BASE-CACHED REMOTE OTA (append-only) ----
  RfwFetch rfw_fetch = RfwFetch::NotRun;  // last Wi-Fi check, remote cache step (base result is reported separately)
  OtaError rfw_fetch_err = OtaError::None;
  bool rfw_storage = false;               // SD present (remote cache usable)
  bool rfw_cached = false;                // a verified cached image exists for the learned remote profile (or any, if unknown)
  char rfw_cached_ver[24] = {0};          // its label
  uint32_t rfw_cached_code = 0;
  bool rfw_remote_known = false;          // the base learned the remote at pairing (RCAP or legacy zeros)
  bool rfw_remote_capable = false;        // that remote advertised the PCF1 receiver
  uint8_t rfw_remote_profile = 0;         // 1 = D3, 2 = D10, 3 = C3 D3
  uint32_t rfw_remote_code = 0;           // remote's reported monotonic version code
  RfwXfer rfw = RfwXfer::Idle;
  uint8_t rfw_pct = 0;                    // 0..100 while Sending
  uint8_t rfw_status = 0;                 // rfw::Status of the last transfer
  bool preparing = false;                 // (appended) registration accepted, the cached images are being checked; no window yet
  // ---- 펌웨어 버전: the OTHER app slot for manual selection (append-only; values are pcslot:: enums, pc_slot.h) ----
  uint8_t slot_scan = 0;                  // pcslot::ScanPhase: NotRun / Reading / Ready / Switching / SwitchFailed
  uint8_t run_state = 0;                  // pcslot::ImgState of the running image
  uint8_t other_state = 0;                // pcslot::ImgState of the other slot (last read)
  uint8_t other_class = 0;                // pcslot::SlotClass of the other slot (last read)
  bool staged = false;                    // boot partition != running partition (a selection already waits for restart)
  char other_ver[24] = {0};               // in-image label of the other slot ("" when unusable)
  uint32_t slot_seq = 0;                  // advances once per completed read
};
// SlotScan: read and classify the other slot (admitted only while stopped; read under the waitable storage reservation, no OTA
// hold, no STOP). SlotSelect (OTA output hold): text = the label the user confirmed;
// the native owner re-identifies, selects it with esp_ota_set_boot_partition and restarts once. Nothing is downloaded or erased.
enum class ConnCmd : uint8_t { OtaCheck = 1, OtaCancel, RemoteEnable, RemoteDisable, PairStart, PairCancel, Unpair,
  SetSsid, SetPsk, ClearWifi,
  SlotScan, SlotSelect };   // (appended)
// Refusal/acceptance of one request (UI shows an honest reason; nothing is silently stopped or started).
enum class ConnResult : uint8_t { Ok = 0, NotStopped, Busy, NoPort, BadInput, NoKey, Refused };
// Implemented by the native radio owner (src/) and by host fakes. Non-blocking requests; the callee copies text.
class ConnPort {
 public:
  virtual ~ConnPort() {}
  virtual ConnResult request(ConnCmd cmd, const char* text, size_t len) = 0;
  virtual void view(ConnView* out) = 0;
};
}  // namespace pc
