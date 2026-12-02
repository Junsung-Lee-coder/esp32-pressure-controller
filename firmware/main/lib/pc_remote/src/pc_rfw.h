#pragma once
// pc_rfw.h -- BASE-CACHED REMOTE OTA: shared remote identity, capability block (RCAP) and transfer frame (PCF1).
// Portable (host-tested); used by the base (cache/server) and by the XIAO remote (client). No Arduino/IDF here.
//  * Remote identity: board "XIAO-ESP32S3", ESP32-S3 chip id 9, app slot 0x140000 (default.csv), IDF v4.4.7.
//    Profiles: 1 = "R3-REMOTE-D3" (button D3), 2 = "R3-REMOTE-D10" (button D10). Release manifests (same schema/keys
//    as ota-manifest.json, same tag): remote-xiao-d3.json / remote-xiao-d10.json.
//  * XIAO ESP32-C3 remote (separate profile 3, never relabelled S3): board "XIAO-ESP32C3", ESP32-C3 chip id 5, RCAP board 2,
//    the same default.csv app slot 0x140000 and IDF v4.4.7; manifest remote-xiao-c3-d3.json. Button D3 = GPIO5 only (C3
//    deep-sleep wake is limited to GPIO0..5, so there is no C3 D10 profile).
//  * In-image identity, each EXACTLY once: "PC-REMOTE-VERSION:<label>\0" and
//    "PC-R3-REMOTE-BOARD:XIAO-ESP32S3;PROFILE:<profile>;SCHEMA:1\0".
//  * RCAP = 20 bytes in the PCN3 Query b[16..35] (HMAC-covered; legacy remotes send zeros => unsupported, never offered).
//  * PCF1 = 248-byte frames (legacy 80-byte receivers drop them by length) under kf = HMAC(nowkey, "PCF1-KEY").
#include "pc_now.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace rfw {

static const char BOARD[] = "XIAO-ESP32S3";
static const uint16_t CHIP = 9;              // ESP_CHIP_ID_ESP32S3 (image header bytes 12..13)
static const uint32_t SLOT = 0x140000;       // arduino-esp32 2.0.17 default.csv app0/app1
static const char IDF[] = "v4.4.7";
static const char BOARD_C3[] = "XIAO-ESP32C3";
static const uint16_t CHIP_C3 = 5;           // ESP_CHIP_ID_ESP32C3
static const uint8_t CAP_BOARD_XIAO_S3 = 1;
static const uint8_t CAP_BOARD_XIAO_C3 = 2;
static const char MARKER_PREFIX[] = "PC-REMOTE-VERSION:";
static const char BINDING_PREFIX[] = "PC-R3-REMOTE-BOARD:";

struct Profile { uint8_t code; const char* name; const char* manifest; const char* stem; const char* board; uint16_t chip; uint8_t cap_board; };
static const int PROFILE_COUNT = 3;
static const Profile PROFILES[PROFILE_COUNT] = {
  {1, "R3-REMOTE-D3", "remote-xiao-d3.json", "d3", BOARD, CHIP, CAP_BOARD_XIAO_S3},
  {2, "R3-REMOTE-D10", "remote-xiao-d10.json", "d10", BOARD, CHIP, CAP_BOARD_XIAO_S3},
  {3, "R3-REMOTE-C3-D3", "remote-xiao-c3-d3.json", "c3d3", BOARD_C3, CHIP_C3, CAP_BOARD_XIAO_C3},
};
inline const Profile* profileByCode(uint8_t c) { for (int i = 0; i < PROFILE_COUNT; ++i) if (PROFILES[i].code == c) return &PROFILES[i]; return nullptr; }
inline int profileIndex(uint8_t c) { for (int i = 0; i < PROFILE_COUNT; ++i) if (PROFILES[i].code == c) return i; return -1; }
inline const Profile* profileByName(const char* n) { if (!n) return nullptr; for (int i = 0; i < PROFILE_COUNT; ++i) if (!strcmp(PROFILES[i].name, n)) return &PROFILES[i]; return nullptr; }

inline bool cat(char* out, size_t cap, size_t* p, const char* s) { const size_t n = strlen(s); if (*p + n + 1 > cap) return false; memcpy(out + *p, s, n); *p += n; out[*p] = 0; return true; }
// "PC-R3-REMOTE-BOARD:<profile board>;PROFILE:<profile>;SCHEMA:1" (the terminating NUL is part of the match)
inline bool binding(const char* profile, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0; size_t p = 0;
  const Profile* pr = profileByName(profile);
  const bool ok = pr && cat(out, cap, &p, BINDING_PREFIX) && cat(out, cap, &p, pr->board) &&
                  cat(out, cap, &p, ";PROFILE:") && cat(out, cap, &p, profile) && cat(out, cap, &p, ";SCHEMA:1");
  if (!ok) out[0] = 0;
  return ok;
}
inline bool versionMarker(const char* label, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0; size_t p = 0;
  const bool ok = label && *label && strlen(label) < 24 && cat(out, cap, &p, MARKER_PREFIX) && cat(out, cap, &p, label);
  if (!ok) out[0] = 0;
  return ok;
}

// Streaming exact-count matcher for a NUL-terminated pattern INCLUDING its NUL (same rule as the base Runner binding).
class Matcher {
 public:
  void reset(const char* pat) { pat_ = pat; len_ = pat ? strlen(pat) + 1 : 0; at_ = 0; found_ = 0; }
  void feed(const uint8_t* b, size_t n) {
    if (!len_) return;
    for (size_t i = 0; i < n; ++i) {
      if (b[i] == uint8_t(pat_[at_])) { if (++at_ == len_) { ++found_; at_ = 0; } }
      else at_ = b[i] == uint8_t(pat_[0]) ? 1 : 0;
    }
  }
  unsigned found() const { return found_; }
 private:
  const char* pat_ = nullptr; size_t len_ = 0, at_ = 0; unsigned found_ = 0;
};

// Early app-image identity for the remote (ESP image magic, chip id, esp_app_desc_t magic, idf family).
static const size_t IMG_CHECK = 176;
inline bool imageHeaderOk(const uint8_t* h, size_t n, uint16_t chip = CHIP) {
  if (!h || n < IMG_CHECK) return false;
  if (h[0] != 0xE9 || h[12] != uint8_t(chip & 0xff) || h[13] != uint8_t(chip >> 8)) return false;
  if (!(h[32] == 0x32 && h[33] == 0x54 && h[34] == 0xCD && h[35] == 0xAB)) return false;
  const size_t L = strlen(IDF);
  if (memcmp(h + 144, IDF, L)) return false;
  return h[144 + L] == 0 || h[144 + L] == '-';
}

// ---------------------------------------------------------------- RCAP (PCN3 Query b[16..35])
static const size_t CAP_SIZE = 20;
static const uint8_t CAP_VERSION = 1;
static const uint8_t CAP_FLAG_PCF1 = 1;      // remote has the PCF1 OTA receiver + rollback self-check
struct Cap { uint8_t capver, board, profile, flags; uint32_t code; uint8_t elf[8]; };
inline void capPack(const Cap& c, uint8_t out[CAP_SIZE]) {
  memset(out, 0, CAP_SIZE); out[0] = 'R'; out[1] = 'C'; out[2] = c.capver; out[3] = c.board; out[4] = c.profile; out[5] = c.flags;
  r3::put32(out + 6, c.code); memcpy(out + 10, c.elf, 8);
}
// Strict: magic, version 1, known profile whose board matches, nonzero code, canonical zero tail. Zeros (legacy) => false.
inline bool capParse(const uint8_t in[CAP_SIZE], Cap* c) {
  if (c) memset(c, 0, sizeof *c);
  if (!in || in[0] != 'R' || in[1] != 'C' || in[2] != CAP_VERSION || !profileByCode(in[4]) || in[3] != profileByCode(in[4])->cap_board) return false;
  if (in[18] || in[19] || r3::u32(in + 6) == 0) return false;
  if (c) { c->capver = in[2]; c->board = in[3]; c->profile = in[4]; c->flags = in[5]; c->code = r3::u32(in + 6); memcpy(c->elf, in + 10, 8); }
  return true;
}
inline bool capOtaCapable(const Cap& c) { return (c.flags & CAP_FLAG_PCF1) != 0; }

// ---------------------------------------------------------------- PCF1 transfer frame (248 B)
static const size_t FW_SIZE = 248, FW_DATA = 176, FW_MAC = 216;
enum FwKind : uint8_t { FwOfferReq = 0x11, FwOffer = 0x12, FwReq = 0x13, FwData = 0x14, FwDone = 0x15, FwAck = 0x17, FwAbort = 0x18 };
inline void fwKey(const uint8_t nowkey[32], uint8_t kf[32]) { pcr::hmac_sha256(nowkey, 32, (const uint8_t*)"PCF1-KEY", 8, kf); }
struct FwPacket {
  uint8_t b[FW_SIZE];
  FwPacket() { memset(b, 0, sizeof b); }
  void init(uint8_t kind, uint64_t session, uint32_t off, uint16_t len, const uint8_t src[6], const uint8_t dst[6]) {
    memset(b, 0, sizeof b); memcpy(b, "PCF1", 4); b[4] = kind; b[5] = r3::CHANNEL; r3::put64(b + 8, session);
    r3::put32(b + 16, off); b[20] = uint8_t(len); b[21] = uint8_t(len >> 8); memcpy(b + 22, src, 6); memcpy(b + 28, dst, 6);
  }
  uint8_t kind() const { return b[4]; }
  uint8_t status() const { return b[6]; }
  uint64_t session() const { return r3::u64(b + 8); }
  uint32_t off() const { return r3::u32(b + 16); }
  uint16_t len() const { return uint16_t(b[20] | (b[21] << 8)); }
  uint8_t* data() { return b + 40; }
  const uint8_t* data() const { return b + 40; }
  void sign(const uint8_t kf[32]) { pcr::hmac_sha256(kf, 32, b, FW_MAC, b + FW_MAC); }
  bool valid(const uint8_t kf[32], const uint8_t src[6], const uint8_t dst[6]) const {
    uint8_t t[32]; pcr::hmac_sha256(kf, 32, b, FW_MAC, t);
    bool z = true; for (int i = 34; i < 40; ++i) z = z && b[i] == 0;
    const bool ok = !memcmp(b, "PCF1", 4) && b[5] == r3::CHANNEL && b[7] == 0 && z && len() <= FW_DATA &&
                    !memcmp(b + 22, src, 6) && !memcmp(b + 28, dst, 6) && pcr::ct_equal(t, b + FW_MAC, 32);
    pcr::secure_zero(t, sizeof t); return ok;
  }
};

// FwOffer data: board[24] profile[16] label[24] u32 code u32 size sha256[32] u16 chip = 106 bytes
static const size_t OFFER_SIZE = 106;
struct Offer { char board[24]; char profile[16]; char label[24]; uint32_t code; uint32_t size; uint8_t sha[32]; uint16_t chip; };
inline bool fieldOk(const uint8_t* f, size_t cap) {   // NUL-terminated printable token with a canonical zero tail
  size_t n = 0; while (n < cap && f[n]) { if (f[n] < 0x21 || f[n] > 0x7e) return false; ++n; }
  if (n == 0 || n >= cap) return false;
  for (size_t i = n; i < cap; ++i) if (f[i]) return false;
  return true;
}
inline void copyField(uint8_t* d, const char* s, size_t cap) { for (size_t i = 0; i + 1 < cap && s[i]; ++i) d[i] = uint8_t(s[i]); }
inline void offerPack(const Offer& o, uint8_t* d) {
  memset(d, 0, OFFER_SIZE);
  copyField(d, o.board, 24); copyField(d + 24, o.profile, 16); copyField(d + 40, o.label, 24);
  r3::put32(d + 64, o.code); r3::put32(d + 68, o.size); memcpy(d + 72, o.sha, 32); d[104] = uint8_t(o.chip); d[105] = uint8_t(o.chip >> 8);
}
inline bool offerParse(const uint8_t* d, size_t n, Offer* o) {
  memset(o, 0, sizeof *o);
  if (!d || n != OFFER_SIZE || !fieldOk(d, 24) || !fieldOk(d + 24, 16) || !fieldOk(d + 40, 24)) return false;
  memcpy(o->board, d, 24); memcpy(o->profile, d + 24, 16); memcpy(o->label, d + 40, 24);
  o->code = r3::u32(d + 64); o->size = r3::u32(d + 68); memcpy(o->sha, d + 72, 32); o->chip = uint16_t(d[104] | (d[105] << 8));
  return true;
}

// Status codes carried in PCF1 b[6] (FwDone/FwAbort/FwAck) and reported in the UI.
enum Status : uint8_t { StOk = 0, StNoImage = 1, StIdentity = 2, StSize = 3, StFlash = 4, StHash = 5, StImage = 6,
  StTimeout = 7, StAborted = 8, StStorage = 9, StNotNewer = 10 };

// ---- remote-side PCN3 decisions (the XIAO firmware uses exactly these; host-tested)
// Offer b[6]: bit0 = legacy "base active" (an older base still sets it; it no longer changes a tap), bit1 = a cached remote
// image is offered (pairing only). START-only remote button: an ordinary tap is always a Press -- the base decides whether it
// starts or is ignored; the long press keeps registration (Pair) / remote OTA consent (FwStart).
static const uint8_t OFFER_ACTIVE = 1, OFFER_FW = 2;
inline r3::Kind remoteCommand(bool pair, uint8_t offer_flags) {
  if (pair) return (offer_flags & OFFER_FW) ? r3::FwStart : r3::Pair;
  return r3::Press;
}
// Ack b[6]: 1 = accepted, 2 = refused, 3 = FwStart accepted AND the transfer session armed.
inline bool ackAccepted(r3::Kind sent, uint8_t disposition) { return disposition == 1 || (sent == r3::FwStart && disposition == 3); }
inline bool ackStartsTransfer(r3::Kind sent, uint8_t disposition) { return sent == r3::FwStart && disposition == 3; }
// First boot of a newly selected image (PENDING_VERIFY): mark it valid only after a LOCAL self-check -- the stored
// pairing key and peer are readable, the replay counters load (NVS layout compatible) and the ESP-NOW peer with the
// derived keys starts. Base reachability is deliberately NOT part of it (the base may be off for days).
enum BootVerdict : uint8_t { BootNormal = 0, BootMarkValid, BootRollback };
inline BootVerdict bootVerdict(bool pending_verify, bool credentials_ok, bool counters_ok, bool radio_ok) {
  if (!pending_verify) return BootNormal;
  return (credentials_ok && counters_ok && radio_ok) ? BootMarkValid : BootRollback;
}

}  // namespace rfw
