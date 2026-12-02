// pc_store.cpp -- 설정/프로그램 직렬화(PCSG/PCPG), A/B 설정 저장소, SD 프로그램 저장소.
// 규칙: 힙 없음, 예외 없음, C++11, 스택 배열 <= ~0.7 KB. 형식/범위/복구 규칙은 docs/STORAGE.md.
#include "pc_store.h"
#include "pc_profile.h"
#include "pc_pid.h"
#include <string.h>

namespace pc {

// ====================================================================== CRC32
uint32_t crc32(const uint8_t* data, size_t len, uint32_t seed) {
  static const uint32_t kTab[16] = {
      0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
      0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
  uint32_t c = ~seed;
  for (size_t i = 0; i < len; i++) {
    c ^= data[i];
    c = (c >> 4) ^ kTab[c & 0xF];
    c = (c >> 4) ^ kTab[c & 0xF];
  }
  return ~c;
}

namespace {

// ------------------------------------------------------------ little-endian 입출력
struct Wr {
  uint8_t* p;
  explicit Wr(uint8_t* b) : p(b) {}
  void u8(uint8_t v) { *p++ = v; }
  void u16(uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p += 2; }
  void u32(uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); p += 4;
  }
  void f32(float f) { uint32_t u; memcpy(&u, &f, 4); u32(u); }
  void raw(const void* s, size_t n) { memcpy(p, s, n); p += n; }
};

struct Rd {
  const uint8_t* p;
  explicit Rd(const uint8_t* b) : p(b) {}
  uint8_t u8() { return *p++; }
  uint16_t u16() { uint16_t v = (uint16_t)(p[0] | (p[1] << 8)); p += 2; return v; }
  uint32_t u32() {
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    p += 4;
    return v;
  }
  float f32() { uint32_t u = u32(); float f; memcpy(&f, &u, 4); return f; }
};

inline bool finiteF(float x) {
  uint32_t u;
  memcpy(&u, &x, 4);
  return ((u >> 23) & 0xFFu) != 0xFFu;    // 지수 전부 1 = Inf/NaN
}
inline bool inr(float v, float lo, float hi) { return finiteF(v) && v >= lo && v <= hi; }
inline bool validAddr(uint8_t a) { return a == 0x76 || a == 0x77; }

const uint8_t kSettingsVersion = 3;   // R21A: v2 + speed-mode fields; v1/v2 are decoded with explicit migration
const uint8_t kSettingsV4 = 4;        // R22J171: v3 + provenance tail; legacy decode layout; current explicit saves use the current encoder format
const uint8_t kSettingsV5 = 5;        // R22J212: v4 + reversal tail; legacy decode layout; current explicit saves use the current encoder format
const uint8_t kSettingsV6 = 6; // only non-default automatic-pressure parameters need this tail
const size_t kSettingsV6Payload = kSettingsV6FileSize - 12;
const uint8_t kProgramVersion = 2;
const size_t kHdr = 8;                       // magic4 ver1 rsv1 payload_len2
const size_t kSettingsPayload = kSettingsFileSize - kHdr - 4;   // 134 (v3)
const size_t kSettingsV4Payload = kSettingsV4FileSize - kHdr - 4;   // 141 (v4)
const size_t kSettingsV5Payload = kSettingsV5FileSize - kHdr - 4;   // 148 (v5)
const size_t kSettingsV2Payload = 98;                          // PCSG v2 = 110 B total
const size_t kProgramPayload = kProgramFileSize - kHdr - 4;     // 1360
const size_t kNameField = kNameMax + 1;      // 25 (NUL 포함)

void putHeader(Wr& w, const char magic[4], uint8_t ver, size_t payload) {
  w.raw(magic, 4);
  w.u8(ver);
  w.u8(0);
  w.u16((uint16_t)payload);
}

// 공통 프레임 검사: 크기/매직/버전/길이/CRC. 반환 Ok 이면 본문은 in+kHdr.
DecodeResult checkFrame(const uint8_t* in, size_t len, const char magic[4], uint8_t ver, size_t payload) {
  if (!in || len < kHdr) return DecodeResult::BadSize;
  if (memcmp(in, magic, 4) != 0) return DecodeResult::BadMagic;
  if (in[4] != ver || in[5] != 0) return DecodeResult::BadVersion;
  const size_t total = kHdr + payload + 4;
  const uint16_t plen = (uint16_t)(in[6] | (in[7] << 8));
  if (len != total || plen != payload) return DecodeResult::BadSize;
  Rd r(in + total - 4);
  if (crc32(in, total - 4) != r.u32()) return DecodeResult::BadCrc;
  return DecodeResult::Ok;
}

void appendCrc(uint8_t* buf, size_t total) {
  Wr w(buf + total - 4);
  w.u32(crc32(buf, total - 4));
}

}  // namespace

// ====================================================================== 설정
// PCSG slots/journal retain the exact old ranges. PCRX v1 contains historical
// triples; v2 uses the same layout and keys for scale values the v1 reader cannot
// represent. The archived limit is never raised to fit a newer scale on rollback.
namespace {
const char* rangeErrorCeil(const Settings& s, float ceil, bool legacy) {
  if (!inr(s.pressure_limit_mmh2o, 100.0f, legacy ? ceil : kPreviousPressureCeilMmH2O)) return "pressure_limit_mmh2o";
  if (!inr(s.target_max_mmh2o, 1.0f, legacy ? s.pressure_limit_mmh2o : ceil)) return "target_max_mmh2o";
  if (!inr(s.display_max_mmh2o, kPressureScaleMinMmH2O, ceil)) return "display_max_mmh2o";
  if (!inr(s.deadband_mmh2o, 0.0f, 200.0f)) return "deadband_mmh2o";
  if (!inr(s.ms_per_mmh2o, 0.05f, 20.0f)) return "ms_per_mmh2o";
  if (s.pulse_us < 20 || s.pulse_us > 400) return "pulse_us";
  if (s.pulse_max_ms > 1000) return "pulse_max_ms";
  if (s.pulse_min_ms < 10 || s.pulse_min_ms > s.pulse_max_ms) return "pulse_min_ms";
  if (s.settle_ms < 200 || s.settle_ms > 10000) return "settle_ms";
  if (s.neutral_us < 1300 || s.neutral_us > 1700) return "neutral_us";
  if (s.jog_max_ms < 20 || s.jog_max_ms > 1000) return "jog_max_ms";
  if (!inr(s.cur_mid_mv, 1000.0f, 3000.0f)) return "cur_mid_mv";
  if (!inr(s.cur_mv_per_a, 20.0f, 2000.0f)) return "cur_mv_per_a";
  if (!inr(s.cur_divider, 0.3f, 3.0f)) return "cur_divider";
  if (!inr(s.trip_ma, 50.0f, 5000.0f)) return "trip_ma";
  if (!inr(s.cur_zero_mv, 1000.0f, 3000.0f)) return "cur_zero_mv";
  if (!inr(s.zero_offset_pa, -125000.0f, 125000.0f)) return "zero_offset_pa";
  if (!validAddr(s.pipe_addr)) return "pipe_addr";
  // Keep the original v7 core range: the real 301 decoder rejects a duplicate
  // sensor address. A warning remains available to the editor, but accepting such
  // a core would strand BOTH legacy rollback slots after two saves.
  if (!(s.atm_addr == 0 || (validAddr(s.atm_addr) && s.atm_addr != s.pipe_addr))) return "atm_addr";
  if (s.brightness > 100) return "brightness";
  if (s.pid.valid && !validPid(s.pid)) return "pid";
  if (!s.pid.valid && (s.pid.kp!=0 || s.pid.ki!=0 || s.pid.kd!=0 || s.pid.gain!=0 || s.pid.tau_s!=0 || s.pid.dead_s!=0 || s.pid.wait_ms!=0)) return "untuned_pid";
  // R21A speed mode. The written offset never exceeds pulse_us (the existing maximum PWM deviation).
  if (s.ctl_mode > 1) return "ctl_mode";
  if (s.spd_period_ms < 50 || s.spd_period_ms > 2000) return "spd_period_ms";
  if (s.spd_max_us < 20 || s.spd_max_us > 400 || (s.ctl_mode == 1 && s.spd_max_us > s.pulse_us)) return "spd_max_us";
  if (s.spd_min_us > 50 || s.spd_min_us >= s.spd_max_us) return "spd_min_us";
  if (s.spd.valid && (!validSpeedTuple(s.spd) || s.spd.open_us + s.spd_min_us > s.spd_max_us || s.spd.close_us + s.spd_min_us > s.spd_max_us)) return "spd";
  // R22J171: an untuned speed tuple keeps no coefficients; it may keep a start offset only with configured/measured evidence
  // (a persisted directional offset without a PID), inside the same output range as a tuned one
  if (!s.spd.valid && (s.spd.kp!=0 || s.spd.ki!=0 || s.spd.kd!=0 || s.spd.gain!=0 || s.spd.tau_s!=0 || s.spd.dead_s!=0 ||
      (s.spd.open_us!=0 && offSrc(s.spd_off,0)==kOsNone) || (s.spd.close_us!=0 && offSrc(s.spd_off,1)==kOsNone))) return "untuned_spd";
  // R22J171 provenance (v4 tail)
  if (s.pid_src > kMsUser || (s.pid_src != kMsIdentified && s.pid_q != 0) || (!s.pid.valid && s.pid_src != kMsNone)) return "pid_src";
  if (s.spd_src > kMsPartial || ((s.spd_src==kMsNone||s.spd_src==kMsUser) && s.spd_q != 0) || (!s.spd.valid && s.spd_src != kMsNone)) return "spd_src";
  if(s.spd.law!=1||s.spd.model_origin>3||s.spd.delay_origin>1||(s.spd.model_origin&&!validSpeedModel(s.spd)))return "spd_model_origin";
  if(s.min_drive_pct<1||s.min_drive_pct>100||s.i_share_pct>100||!inr(s.response_ratio,1,20))return "hybrid";
  if ((s.spd_off >> 4) != 0 || offSrc(s.spd_off,0) > kOsConfigured || offSrc(s.spd_off,1) > kOsConfigured) return "spd_off";
  if (!s.spd.valid && (s.spd.open_us > 400 || s.spd.close_us > 400 || s.spd.open_us + s.spd_min_us > s.spd_max_us || s.spd.close_us + s.spd_min_us > s.spd_max_us)) return "spd_off";
  // R22J212. detect_ma has the existing trip_ma range; rev_ms stays inside the existing 1000 ms pulse ceiling. A threshold at or above trip_ma is a
  // saved and reported state (it never acts), not a range error: the two are set on different pages and neither may silently move the other.
  const JamConfig& j = s.jam;
  if (j.detect_ma < 50 || j.detect_ma > 5000 || j.rev_ms < 20 || j.rev_ms > 1000 || j.period_ms < 50 || j.period_ms > 60000) return "jam";
  if(!inr(j.noise_mult,kJamNoiseMultMin,kJamNoiseMultMax))return "jam_noise_mult";
  if(j.observation_ms<kJamObservationMinMs||j.observation_ms>kJamObservationMaxMs)return "jam_observation_ms";
  return nullptr;
}
}  // namespace
const char* settingsRangeError(const Settings& s) {
  if (const char* e = rangeErrorCeil(s, kPressureCeilMmH2O, false)) return e;
  // Main121: runtime / editor / Console range of the escape settings (PCEX only; legacySettingsRangeError -- the record -- is unchanged)
  if (s.esc_us < kEscUsMin || s.esc_us > kEscUsMax) return "esc_us";
  if (!escMsValid(s.esc_ms)) return "esc_ms";
  return nullptr;
}
const char* legacySettingsRangeError(const Settings& s) { return rangeErrorCeil(s, kLegacyPressureCeilMmH2O, true); }

bool settingsNeedRangeSidecar(const Settings& s) {
  return !(s.pressure_limit_mmh2o <= kLegacyPressureCeilMmH2O && s.display_max_mmh2o <= kLegacyPressureCeilMmH2O &&
           s.target_max_mmh2o <= s.pressure_limit_mmh2o);
}
// Each of the three fields keeps its current value when an old reader accepts it, otherwise the value of `base` (the active stored
// record = the last compatible value of that field). target_max stays <= the projected limit. No other field changes.
Settings legacySettingsProjection(const Settings& s, const Settings& base) {
  Settings r = s;
  if (!(s.pressure_limit_mmh2o <= kLegacyPressureCeilMmH2O)) r.pressure_limit_mmh2o = base.pressure_limit_mmh2o;
  if (!(s.display_max_mmh2o <= kLegacyPressureCeilMmH2O)) r.display_max_mmh2o = base.display_max_mmh2o;
  if (!(s.target_max_mmh2o <= r.pressure_limit_mmh2o)) r.target_max_mmh2o = base.target_max_mmh2o;
  return r;
}

// ---- PCRX v1 pressure-range sidecar: "PCRX" ver 1 rsv 0 len u16 | record generation u32 | CRC32 of the paired PCSG record bytes u32 |
//      limit f32 | target max f32 | display max f32 | CRC32. Old firmware never reads these keys.
size_t encodeRangeSidecar(uint32_t record_generation, uint32_t record_crc, const Settings& s, uint8_t* out, size_t cap) {
  if (!out || cap < kRangeSidecarSize || settingsRangeError(s)) return 0;
  const bool v1 = s.target_max_mmh2o <= s.pressure_limit_mmh2o && s.display_max_mmh2o <= kPreviousPressureCeilMmH2O;
  Wr w(out); putHeader(w, "PCRX", v1 ? 1 : 2, kRangeSidecarSize - 12);
  w.u32(record_generation); w.u32(record_crc);
  w.f32(s.pressure_limit_mmh2o); w.f32(s.target_max_mmh2o); w.f32(s.display_max_mmh2o);
  appendCrc(out, kRangeSidecarSize);
  return kRangeSidecarSize;
}
bool decodeRangeSidecar(const uint8_t* in, size_t len, RangeSidecar* out) {
  const bool v1 = checkFrame(in, len, "PCRX", 1, kRangeSidecarSize - 12) == DecodeResult::Ok;
  if (!v1 && checkFrame(in, len, "PCRX", 2, kRangeSidecarSize - 12) != DecodeResult::Ok) return false;
  Rd r(in + kHdr); RangeSidecar x;
  x.record_generation = r.u32(); x.record_crc = r.u32();
  x.pressure_limit_mmh2o = r.f32(); x.target_max_mmh2o = r.f32(); x.display_max_mmh2o = r.f32();
  if (!inr(x.pressure_limit_mmh2o, 100.0f, kPreviousPressureCeilMmH2O) ||
      !inr(x.target_max_mmh2o, 1.0f, v1 ? x.pressure_limit_mmh2o : kPressureCeilMmH2O) ||
      !inr(x.display_max_mmh2o, kPressureScaleMinMmH2O, v1 ? kPreviousPressureCeilMmH2O : kPressureCeilMmH2O)) return false;
  if (out) *out = x;
  return true;
}

// ---- Main121 PCEX v1 escape sidecar: "PCEX" ver 1 rsv 0 len u16 | record generation u32 | record content CRC32 u32 | esc_us u16 |
//      esc_ms u16 | CRC32. Out-of-range values fail the decode (never applied).
size_t encodeEscSidecar(uint32_t record_generation, uint32_t record_ccrc, const Settings& s, uint8_t* out, size_t cap) {
  if (!out || cap < kEscSidecarSize || settingsRangeError(s)) return 0;
  Wr w(out); putHeader(w, "PCEX", 1, kEscSidecarSize - 12);
  w.u32(record_generation); w.u32(record_ccrc); w.u16(s.esc_us); w.u16(s.esc_ms);
  appendCrc(out, kEscSidecarSize);
  return kEscSidecarSize;
}
bool decodeEscSidecar(const uint8_t* in, size_t len, EscSidecar* out) {
  if (checkFrame(in, len, "PCEX", 1, kEscSidecarSize - 12) != DecodeResult::Ok) return false;
  Rd r(in + kHdr); EscSidecar x;
  x.record_generation = r.u32(); x.record_ccrc = r.u32(); x.esc_us = r.u16(); x.esc_ms = r.u16();
  if (x.esc_us < kEscUsMin || x.esc_us > kEscUsMax || !escMsValid(x.esc_ms)) return false;
  if (out) *out = x;
  return true;
}
const char* escSidecarStateStr(uint8_t st) {
  switch (st) {
    case kEsApplied: return "sidecar";
    case kEsNone: return "legacy_fallback_no_sidecar";
    case kEsUnbound: return "legacy_fallback_unbound_or_invalid";
    case kEsAmbiguous: return "legacy_fallback_ambiguous";
    case kEsUnknown: return "legacy_fallback_unreadable";
    default: return "factory_defaults_no_record";   // Main122: no valid record -> Settings() = factory values (not the legacy fallback)
  }
}

// R22J171: the record carries nothing beyond PCSG v3 (whose decode derives exactly these provenance values): this predicate describes legacy v3 representability, not the current encoder's write policy.
bool settingsV3Representable(const Settings& s) {
  return s.pid_src == kMsNone && s.pid_q == 0 && s.spd_src == kMsNone && s.spd_q == 0 &&
         s.spd_off == (s.spd.valid ? offPack(kOsConfigured, kOsConfigured) : 0) && jamIsDefault(s.jam);
}

bool settingsInRange(const Settings& s) { return settingsRangeError(s) == nullptr; }

size_t encodeSettings(const Settings& s, uint8_t* out, size_t cap) {
  const bool v6=true,v5=false,v4=false; // v7 always writes one complete typed record; legacy remains read-only
  const size_t total=kSettingsV7FileSize;
  if(!out||cap<total||legacySettingsRangeError(s))return 0;   // Main118: a record never carries a value an old reader rejects
  Wr w(out);putHeader(w,"PCSG",7,total-12);
  w.u32(s.generation);
  w.f32(s.pressure_limit_mmh2o);
  w.f32(s.target_max_mmh2o);
  w.f32(s.display_max_mmh2o);
  w.f32(s.deadband_mmh2o);
  w.f32(s.ms_per_mmh2o);
  w.u16(s.pulse_us);
  w.u16(s.pulse_min_ms);
  w.u16(s.pulse_max_ms);
  w.u16(s.settle_ms);
  w.u16(s.neutral_us);
  w.u16(s.jog_max_ms);
  w.u8(s.invert_dir ? 1 : 0);
  w.f32(s.cur_mid_mv);
  w.f32(s.cur_mv_per_a);
  w.f32(s.cur_divider);
  w.f32(s.trip_ma);
  w.u8(s.cur_zero_acquired ? 1 : 0);
  w.f32(s.cur_zero_mv);
  w.f32(s.zero_offset_pa);
  w.u8(s.zero_valid ? 1 : 0);
  w.u8(s.pipe_addr);
  w.u8(s.atm_addr);
  w.u8(s.remote_enabled ? 1 : 0);
  w.u8(s.detach_after_stop ? 1 : 0);
  w.u8(s.brightness);
  w.u8(s.ack_current_nominal ? 1 : 0);
  w.u8(s.pid.valid ? 1 : 0);
  w.f32(s.pid.kp); w.f32(s.pid.ki); w.f32(s.pid.kd);
  w.f32(s.pid.gain); w.f32(s.pid.tau_s); w.f32(s.pid.dead_s); w.u32(s.pid.wait_ms);
  // v3 (R21A) tail
  w.u8(s.ctl_mode); w.u8(s.spd.valid ? 1 : 0);
  w.f32(s.spd.kp); w.f32(s.spd.ki); w.f32(s.spd.kd); w.f32(s.spd.gain); w.f32(s.spd.tau_s); w.f32(s.spd.dead_s);
  w.u16(s.spd.open_us); w.u16(s.spd.close_us);
  w.u16(s.spd_period_ms); w.u16(s.spd_min_us); w.u16(s.spd_max_us);
  if (v4 || v5 || v6) { w.u8(s.pid_src); w.u16(s.pid_q); w.u8(s.spd_src); w.u16(s.spd_q); w.u8(s.spd_off); }   // R22J171 tail
  if (v5 || v6) { const JamConfig& j = s.jam; w.u8(j.enabled ? 1 : 0); w.u16(j.detect_ma); w.u16(j.rev_ms); w.u16(j.period_ms); }   // R22J212 tail
  if(v6){w.f32(s.jam.noise_mult);w.u16(s.jam.observation_ms);}
  w.u8(s.min_drive_pct);w.u8(s.i_share_pct);w.f32(s.response_ratio);
  w.u8(s.spd.model_origin);w.u8(s.spd.delay_origin);w.u8(s.spd.law);
  appendCrc(out, total);
  return total;
}

DecodeResult decodeSettings(const uint8_t* in, size_t len, Settings* out) {
  const bool legacy = in && len == 81 && in[4] == 1;
  const bool v2 = !legacy && in && len > 4 && in[4] == 2;   // R21A: previous current format, any length (frame check owns size errors)
  const bool v4 = !legacy && !v2 && in && len > 4 && in[4] == kSettingsV4;   // R22J171
  const bool v5 = !legacy && !v2 && !v4 && in && len > 4 && in[4] == kSettingsV5;   // R22J212
  const bool v7 = in && len>4 && in[4]==7;
  const bool v6 = v7 || (in && len>4 && in[4]==kSettingsV6);
  DecodeResult fr = checkFrame(in, len, "PCSG", legacy ? 1 : (v2 ? 2 : (v7 ? 7 : v6 ? kSettingsV6 : v5 ? kSettingsV5 : v4 ? kSettingsV4 : kSettingsVersion)),
                               legacy ? 69 : (v2 ? kSettingsV2Payload : (v7 ? kSettingsV7FileSize-12 : v6 ? kSettingsV6Payload : v5 ? kSettingsV5Payload : v4 ? kSettingsV4Payload : kSettingsPayload)));
  if (fr != DecodeResult::Ok) return fr;
  Settings s;
  Rd r(in + kHdr);
  bool boolBad = false;
  auto b = [&boolBad](uint8_t v) -> bool { if (v > 1) boolBad = true; return v != 0; };
  s.generation = r.u32();
  s.pressure_limit_mmh2o = r.f32();
  s.target_max_mmh2o = r.f32();
  s.display_max_mmh2o = r.f32();
  s.deadband_mmh2o = r.f32();
  s.ms_per_mmh2o = r.f32();
  s.pulse_us = r.u16();
  s.pulse_min_ms = r.u16();
  s.pulse_max_ms = r.u16();
  s.settle_ms = r.u16();
  s.neutral_us = r.u16();
  s.jog_max_ms = r.u16();
  s.invert_dir = b(r.u8());
  s.cur_mid_mv = r.f32();
  s.cur_mv_per_a = r.f32();
  s.cur_divider = r.f32();
  s.trip_ma = r.f32();
  s.cur_zero_acquired = b(r.u8());
  s.cur_zero_mv = r.f32();
  s.zero_offset_pa = r.f32();
  s.zero_valid = b(r.u8());
  s.pipe_addr = r.u8();
  s.atm_addr = r.u8();
  s.remote_enabled = b(r.u8());
  s.detach_after_stop = b(r.u8());
  s.brightness = r.u8();
  s.ack_current_nominal = b(r.u8());
  if (!legacy) {
    s.pid.valid=b(r.u8());s.pid.kp=r.f32();s.pid.ki=r.f32();s.pid.kd=r.f32();
    s.pid.gain=r.f32();s.pid.tau_s=r.f32();s.pid.dead_s=r.f32();s.pid.wait_ms=r.u32();
  }
  if (!legacy && !v2) {
    s.ctl_mode=r.u8();s.spd.valid=b(r.u8());
    s.spd.kp=r.f32();s.spd.ki=r.f32();s.spd.kd=r.f32();s.spd.gain=r.f32();s.spd.tau_s=r.f32();s.spd.dead_s=r.f32();
    s.spd.open_us=r.u16();s.spd.close_us=r.u16();
    s.spd_period_ms=r.u16();s.spd_min_us=r.u16();s.spd_max_us=r.u16();
  } else {
    // Explicit v1/v2 migration: legacy time controller stays selected, the speed tuple stays untuned (no time-mode
    // coefficient is converted), cadence/minimum keep their documented defaults and the maximum offset is the smaller
    // of its default and the record's own pulse_us (never above the existing maximum deviation).
    s.ctl_mode=0;s.spd=SpeedConfig();s.spd_period_ms=100;s.spd_min_us=1;s.spd_max_us=s.pulse_us<100?s.pulse_us:100;
  }
  if (v4 || v5 || v6) { s.pid_src=r.u8();s.pid_q=r.u16();s.spd_src=r.u8();s.spd_q=r.u16();s.spd_off=r.u8(); }
  else {
    // R22J171 explicit v1..v3 migration: origin of a saved tuple unknown (kMsNone, no quality: never shown as identified, LIMITED or
    // user-configured); a saved valid speed tuple's start offsets are its configured values (not a measurement); untuned: no evidence
    s.pid_src=kMsNone;s.pid_q=0;s.spd_src=kMsNone;s.spd_q=0;s.spd_off=s.spd.valid?offPack(kOsConfigured,kOsConfigured):0;
  }
  // R22J212: v1..v4 records keep the JamConfig defaults (off); an explicit Save uses the current encoder, including the current reversal fields
  if (v5 || v6) { JamConfig& j=s.jam;j.enabled=b(r.u8());j.detect_ma=r.u16();j.rev_ms=r.u16();j.period_ms=r.u16(); }
  if(v6){s.jam.noise_mult=r.f32();s.jam.observation_ms=r.u16();}
  if(v7){s.min_drive_pct=r.u8();s.i_share_pct=r.u8();s.response_ratio=r.f32();s.spd.model_origin=r.u8();s.spd.delay_origin=r.u8();s.spd.law=r.u8();}
  else { // no automatic gain conversion/retune/Save. Time records stay archival time units.
    s.spd.model_origin=s.spd.valid&&s.spd_src==kMsIdentified&&!(s.spd_q&kTqLimited)?1:0; // legacy LIMITED identifies coefficients, not complete model support
    s.spd.delay_origin=s.spd.model_origin?1:0;s.spd.law=1;
    // v1..v4 had these historical field defaults, not the new initial values.
    if(!(v5||v6)){s.jam.detect_ma=1000;s.jam.rev_ms=200;}
  }
  if (boolBad || legacySettingsRangeError(s)) return DecodeResult::BadRange;   // the record's own (pre-118) range, as every reader
  if (out) *out = s;
  return DecodeResult::Ok;
}

// ---------------------------------------------------------------- SettingsStore
namespace {

const char* const kSlotKey[2] = {"pcs_a", "pcs_b"};
static_assert(kSettingsV7FileSize==175,"v7 exact byte extent");
static_assert(kSettingsMaxFileSize<=192,"all settings/journal/readback bytes fit native slot cap");
const size_t kSlotCap = 192;      // 읽기 상한. 이보다 큰 블롭은 읽기 실패 = 무효 슬롯. (R21A v3 146 B, R22J171 v4 153 B)

struct Slot {
  bool present;
  bool uncertain;
  DecodeResult res;
  Settings s;
  uint32_t crc;   // Main118: CRC32 of the record bytes as stored (PCRX sidecar binding)
  uint32_t ccrc;  // Main121: the record's content CRC (CRC32 of its body = its stored trailer; PCEX binding)
};
inline uint32_t contentCrc(const uint8_t* b, size_t n) { return n >= 4 ? crc32(b, n - 4) : 0; }

void readSlot(KvStore& kv, int i, Slot* sl) {
  uint8_t buf[kSlotCap];
  size_t n = (size_t)-1;
  sl->present = false;sl->uncertain=false;sl->crc=0;sl->ccrc=0;
  sl->res = DecodeResult::BadSize;
  if (!kv.read(kSlotKey[i], buf, sizeof buf, &n)) {sl->uncertain=n==(size_t)-1||(n>0&&n<=sizeof(buf));return;}
  sl->present = true;
  sl->res = decodeSettings(buf, n, &sl->s);
  if (n <= sizeof buf) { sl->crc = crc32(buf, n); sl->ccrc = contentCrc(buf, n); }
}

// 0 missing, 1 verified prior, -1 unreadable/corrupt: never adopt a candidate under unknown rollback state.
int readPidPrior(KvStore& kv,Settings* prior,uint32_t* crc=nullptr,uint32_t* ccrc=nullptr){
 uint8_t bytes[kSettingsMaxFileSize];size_t length=(size_t)-1;   // R22J171: a supported settings-codec journal
 if(!kv.read("pid_prev",bytes,sizeof(bytes),&length))return length==0?0:-1;
 if(crc&&length<=sizeof(bytes))*crc=crc32(bytes,length);
 if(ccrc&&length<=sizeof(bytes))*ccrc=contentCrc(bytes,length);   // Main121
 return decodeSettings(bytes,length,prior)==DecodeResult::Ok?1:-1;
}

// Main118 PCRX: replace the three range fields of a loaded record by the sidecar bound to exactly that record (same generation and
// same CRC32 of the stored record bytes). Either per-slot key may hold it (the prior record's sidecar survives a rollback that rewrites
// the prior bytes into the other slot). No binding, two differing bindings, or a result outside the runtime range: the record is used
// as stored (its own, lower last-compatible values). Returns the RangeSidecarState.
// Main118 N4 note: every valid stored record ends with the CRC32 of its preceding bytes, so the CRC32 of the whole stored record is the
// CRC-32 residue 0x2144DF1C for EVERY valid record. The binding therefore distinguishes records by generation only, not by content:
// any record at a bound generation selects that sidecar. The store's protection is the generation rule plus the rollback / commit
// censuses, which keep only binders of the prior and the new record.
uint8_t applyRangeSidecar(KvStore& kv, Settings* s, uint32_t record_crc) {
  RangeSidecar found; int hits = 0; bool unknown = false;
  for (int i = 0; i < 2; ++i) {
    uint8_t b[kRangeSidecarSize + 4]; size_t n = (size_t)-1; RangeSidecar x;
    if (!kv.read(kRangeSidecarKey[i], b, sizeof b, &n)) { if (n != 0) unknown = true; continue; }
    if (!decodeRangeSidecar(b, n, &x) || x.record_generation != s->generation || x.record_crc != record_crc) continue;
    if (hits && (memcmp(&x.pressure_limit_mmh2o, &found.pressure_limit_mmh2o, 4) || memcmp(&x.target_max_mmh2o, &found.target_max_mmh2o, 4) ||
                 memcmp(&x.display_max_mmh2o, &found.display_max_mmh2o, 4))) return kRsAmbiguous;
    found = x; ++hits;
  }
  if (!hits) return unknown ? kRsUnknown : kRsNone;
  Settings t = *s;
  t.pressure_limit_mmh2o = found.pressure_limit_mmh2o; t.target_max_mmh2o = found.target_max_mmh2o; t.display_max_mmh2o = found.display_max_mmh2o;
  if (settingsRangeError(t)) return kRsInvalid;
  *s = t;
  return kRsApplied;
}
// Main118 N1: one PCRX key against one record: 0 absent (the store's documented NOT_FOUND = length 0), 1 binds exactly that record
// (generation + CRC32 of its stored bytes), 2 other bytes (another record's binding or a torn blob), -1 unreadable. An unreadable key
// is never taken as absent.
int sidecarState(KvStore& kv, int i, uint32_t record_generation, uint32_t record_crc) {
  uint8_t b[kRangeSidecarSize + 4]; size_t n = (size_t)-1; RangeSidecar x;
  if (!kv.read(kRangeSidecarKey[i], b, sizeof b, &n)) return n == 0 ? 0 : -1;
  return (decodeRangeSidecar(b, n, &x) && x.record_generation == record_generation && x.record_crc == record_crc) ? 1 : 2;
}
// Main121: the escape values of a loaded record. The legacy fallback is written FIRST, so nothing a caller held before (RAM, another
// record) survives; only one binder of exactly this record (generation + content CRC), or two identical ones, replaces it.
uint8_t applyEscSidecar(KvStore& kv, Settings* s, uint32_t record_ccrc) {
  s->esc_us = PC_CORE_MINIMAL ? kEscUsFactory : kEscUsLegacy;
  s->esc_ms = PC_CORE_MINIMAL ? kEscMsFactory : kEscMsLegacy;
  EscSidecar found; int hits = 0; bool unknown = false, other = false;
  for (int i = 0; i < 2; ++i) {
    uint8_t b[kEscSidecarSize + 4]; size_t n = (size_t)-1; EscSidecar x;
    if (!kv.read(kEscSidecarKey[i], b, sizeof b, &n)) { if (n != 0) unknown = true; continue; }
    if (!decodeEscSidecar(b, n, &x) || x.record_generation != s->generation || x.record_ccrc != record_ccrc) { other = true; continue; }
    if (hits && (x.esc_us != found.esc_us || x.esc_ms != found.esc_ms)) return kEsAmbiguous;
    found = x; ++hits;
  }
  if (!hits) return unknown ? kEsUnknown : other ? kEsUnbound : kEsNone;
  s->esc_us = found.esc_us; s->esc_ms = found.esc_ms;
  return kEsApplied;
}
// One PCEX key against one record: 0 absent, 1 binds exactly that record, 2 other bytes, -1 unreadable (never taken as absent).
int escKeyState(KvStore& kv, int i, uint32_t record_generation, uint32_t record_ccrc) {
  uint8_t b[kEscSidecarSize + 4]; size_t n = (size_t)-1; EscSidecar x;
  if (!kv.read(kEscSidecarKey[i], b, sizeof b, &n)) return n == 0 ? 0 : -1;
  return (decodeEscSidecar(b, n, &x) && x.record_generation == record_generation && x.record_ccrc == record_ccrc) ? 1 : 2;
}
// Same settings including the exact float bits of the three range fields (which the legacy record cannot carry above its ceiling).
bool sameEffective(const Settings& a, const Settings& b) {
  if (memcmp(&a.pressure_limit_mmh2o, &b.pressure_limit_mmh2o, 4) || memcmp(&a.target_max_mmh2o, &b.target_max_mmh2o, 4) ||
      memcmp(&a.display_max_mmh2o, &b.display_max_mmh2o, 4)) return false;
  const Settings d; Settings x = a, y = b;
  x.pressure_limit_mmh2o = y.pressure_limit_mmh2o = d.pressure_limit_mmh2o; x.target_max_mmh2o = y.target_max_mmh2o = d.target_max_mmh2o;
  x.display_max_mmh2o = y.display_max_mmh2o = d.display_max_mmh2o;
  uint8_t p[kSettingsMaxFileSize], q[kSettingsMaxFileSize];
  const size_t n = encodeSettings(x, p, sizeof p), m = encodeSettings(y, q, sizeof q);
  return n && n == m && !memcmp(p, q, n) && a.esc_us == b.esc_us && a.esc_ms == b.esc_ms;   // Main121: + the PCEX fields
}
// The App projects the effective historical ranges on boot, without touching
// storage. Compare the rollback selection in that same view; candidate and
// pre-commit verification still compare every exact field via sameEffective.
bool samePrior(Settings decoded, Settings prior) {
  if (sameEffective(decoded, prior)) return true;
  if (prior.target_max_mmh2o != prior.display_max_mmh2o) return false;
  migratePressureScale(decoded);
  return sameEffective(decoded, prior);
}
// a 가 b 보다 새로운가 (wraparound 안전: 부호 있는 32비트 차)
inline bool newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

// 두 슬롯을 읽어 활성 슬롯(0/1/-1) 결정. 둘 다 유효하고 세대 같으면 A.
int pickActive(const Slot sl[2]) {
  const bool va = sl[0].res == DecodeResult::Ok, vb = sl[1].res == DecodeResult::Ok;
  if (va && vb) return newer(sl[1].s.generation, sl[0].s.generation) ? 1 : 0;
  if (va) return 0;
  if (vb) return 1;
  return -1;
}

}  // namespace

bool SettingsStore::loadDetailed(Settings* out, SettingsLoadInfo* info) {
  if (!out || !info) return false;
  Slot sl[2];
  readSlot(kv_, 0, &sl[0]);
  readSlot(kv_, 1, &sl[1]);
  *info = SettingsLoadInfo();
  for (int i = 0; i < 2; i++) { info->present[i] = sl[i].present; info->result[i] = sl[i].res; }
  Settings prior;uint32_t prior_crc=0,prior_ccrc=0;const int journal=readPidPrior(kv_,&prior,&prior_crc,&prior_ccrc);
  if(journal<0){*out=Settings();info->defaults_used=true;esc_state_.store(kEsDefaults);return true;}
  if(journal>0){info->range_sidecar=applyRangeSidecar(kv_,&prior,prior_crc);info->esc_sidecar=applyEscSidecar(kv_,&prior,prior_ccrc);esc_state_.store(info->esc_sidecar);
   *out=prior;info->defaults_used=false;info->active=-2;return true;}
  const int a = pickActive(sl);
  info->active = a;
  if (a >= 0) {
    Settings eff = sl[a].s;
    info->range_sidecar = applyRangeSidecar(kv_, &eff, sl[a].crc);
    info->esc_sidecar = applyEscSidecar(kv_, &eff, sl[a].ccrc);   // Main121
    *out = eff;
    info->defaults_used = false;
  } else {
    *out = Settings();
    info->defaults_used = true;
  }
  esc_state_.store(info->esc_sidecar);
  return true;
}

bool SettingsStore::load(Settings* out, bool* defaults_used) {
  if (!out) return false;
  SettingsLoadInfo info;
  if (!loadDetailed(out, &info)) return false;
  if (defaults_used) *defaults_used = info.defaults_used;
  return true;
}

bool SettingsStore::save(Settings* s) {return saveGuarded(s,nullptr,nullptr);}
bool SettingsStore::saveGuarded(Settings* s,bool (*permit)(void*),void* context) {
 if(!s||!settingsInRange(*s)||(permit&&!permit(context))||!recoverPidRollback())return false;
   Slot slots[2];readSlot(kv_,0,&slots[0]);readSlot(kv_,1,&slots[1]);
   if(slots[0].uncertain||slots[1].uncertain)return false;
   const int active=pickActive(slots);Settings prior=active>=0?slots[active].s:Settings();
   if(active>=0){applyRangeSidecar(kv_,&prior,slots[active].crc);applyEscSidecar(kv_,&prior,slots[active].ccrc);}   // Main118/121: the effective prior (record + bound PCRX + PCEX)
   return savePidGuarded(s,prior,permit,context);
}
bool SettingsStore::recoverPidRollback(const Settings* known){
 Settings prior;if(known)prior=*known;else{int state=readPidPrior(kv_,&prior);if(state<=0)return state==0;}
 uint8_t expected[kSettingsMaxFileSize],back[kSettingsMaxFileSize];const size_t n=encodeSettings(prior,expected,sizeof(expected));if(!n)return false;   // R22J171: the current encoder's returned length
 // A failed final erase may already have removed the journal index. Rebind
 // rollback to durable prior bytes BEFORE candidate cleanup, not only to RAM.
 // Do not short-circuit cleanup on a write error: native replacement can have
 // taken effect, and removing the candidate is the independent fallback.
 if(known)kv_.write("pid_prev",expected,n);
 int keep=-1;
 for(int index=0;index<2;++index){size_t length=0;if(kv_.read(kSlotKey[index],back,sizeof(back),&length)&&length==n&&!memcmp(back,expected,n))keep=index;}
 if(keep<0){keep=0;size_t length=0;if(!kv_.write(kSlotKey[keep],expected,n)||!kv_.read(kSlotKey[keep],back,sizeof(back),&length)||length!=n||memcmp(back,expected,n))return false;}
 if(!kv_.erase(kSlotKey[1-keep])){
  // Cleanup did not establish prior-only slots. Reassert recovery ownership
  // even if the first restoration write failed; never remove this marker.
  kv_.write("pid_prev",expected,n);return false;
 }
 // Main118 N1: the same rule for the PCRX range sidecars. A sidecar the rolled-back candidate wrote binds that candidate's generation and
 // projected bytes, and a later save of the same generation and bytes would select it (an uncommitted higher range). The journal is
 // removed only after every PCRX key reads back absent or bound to the prior itself; an erase or readback that cannot establish this
 // keeps the journal, so the loader keeps returning the verified prior and the next save retries this cleanup first.
 {const uint32_t prior_crc=crc32(expected,n);
  for(int index=0;index<2;++index){
   int state=sidecarState(kv_,index,prior.generation,prior_crc);
   if(state==0||state==1)continue;
   kv_.erase(kRangeSidecarKey[index]);
   state=sidecarState(kv_,index,prior.generation,prior_crc);
   if(state!=0&&state!=1){kv_.write("pid_prev",expected,n);return false;}
  }}
 // Main121: the same rule for the PCEX escape sidecars (bound by generation + content CRC): a binder of the rolled-back candidate is
 // removed before the journal; an erase / readback that cannot establish absent-or-prior keeps the journal.
 {const uint32_t prior_ccrc=contentCrc(expected,n);
  for(int index=0;index<2;++index){
   int state=escKeyState(kv_,index,prior.generation,prior_ccrc);
   if(state==0||state==1)continue;
   kv_.erase(kEscSidecarKey[index]);
   state=escKeyState(kv_,index,prior.generation,prior_ccrc);
   if(state!=0&&state!=1){kv_.write("pid_prev",expected,n);return false;}
  }}
 return kv_.erase("pid_prev"); // only prior remains before removing rollback metadata
}
bool SettingsStore::savePidGuarded(Settings* candidate,const Settings& prior,bool (*permit)(void*),void* context){
 return savePidResult(candidate,prior,permit,permit,context).saved();
}
SettingsSaveResult SettingsStore::savePidResult(Settings* candidate,const Settings& prior,
    bool (*permit)(void*),bool (*admit)(void*),void* context){
 SettingsSaveResult result;
 if(!candidate||!settingsInRange(*candidate)){result.io_error=true;return result;}
 Settings next=*candidate;
 const float requested_target=next.target_max_mmh2o, requested_display=next.display_max_mmh2o;
 auto publish=[&](){
  *candidate=next;
  candidate->target_max_mmh2o=requested_target;candidate->display_max_mmh2o=requested_display;
  esc_state_.store(kEsApplied);
 };
 // Main118: the journal and every slot hold LEGACY records (legacySettingsProjection against the active record = the last compatible
 // range values); the effective prior/next (with their exact range values) are compared through the loader's own record + PCRX view.
 Settings priorL=prior;
 // Read selection independently of API return values: eager mutations can fail
 // after effect, and cleanup failure is not proof of rollback.
 auto selected=[&]()->SettingsSelection{
  Settings journal;uint32_t journal_crc=0,journal_ccrc=0;const int j=readPidPrior(kv_,&journal,&journal_crc,&journal_ccrc);
  if(j<0)return SettingsSelection::Unknown;
  if(j>0){applyRangeSidecar(kv_,&journal,journal_crc);applyEscSidecar(kv_,&journal,journal_ccrc);return samePrior(journal,prior)?SettingsSelection::Prior:SettingsSelection::Unknown;}
  Slot slots[2];readSlot(kv_,0,&slots[0]);readSlot(kv_,1,&slots[1]);
  if(slots[0].uncertain||slots[1].uncertain)return SettingsSelection::Unknown;
  const int a=pickActive(slots);if(a<0)return SettingsSelection::Unknown;
  Settings eff=slots[a].s;applyRangeSidecar(kv_,&eff,slots[a].crc);applyEscSidecar(kv_,&eff,slots[a].ccrc);
  if(result.admitted&&sameEffective(eff,next))return SettingsSelection::Committed;
  return samePrior(eff,prior)?SettingsSelection::Prior:SettingsSelection::Unknown;
 };
 auto finish=[&]()->SettingsSaveResult{
  result.selection=selected();
  if(result.selection==SettingsSelection::Committed)publish();
  return result;
 };
 // No stale transaction even begins recovery/mutation under a revoked permit.
 if(permit&&!permit(context))return finish();
 if(!recoverPidRollback()){result.io_error=true;return finish();}
 {Slot slots[2];readSlot(kv_,0,&slots[0]);readSlot(kv_,1,&slots[1]);
  if(slots[0].uncertain||slots[1].uncertain){result.io_error=true;return finish();}
  const int a=pickActive(slots);
  if (a >= 0) {
    // Journal the previous compatible range bytes, not the migrated App view.
    // The bound PCRX, if any, is still the authoritative prior extension.
    priorL.pressure_limit_mmh2o = slots[a].s.pressure_limit_mmh2o;
    priorL.target_max_mmh2o = slots[a].s.target_max_mmh2o;
    priorL.display_max_mmh2o = slots[a].s.display_max_mmh2o;
    // An unrelated Save must not create a range extension merely because the
    // App shows the projected maxima as one value. Keep the underlying pair
    // until the scale itself changes, including the normal +1 generation.
    if (slots[a].s.generation==prior.generation && requested_target==requested_display &&
        requested_target==prior.target_max_mmh2o && requested_display==prior.display_max_mmh2o &&
        next.pressure_limit_mmh2o==prior.pressure_limit_mmh2o) {
      Settings raw=slots[a].s;applyRangeSidecar(kv_,&raw,slots[a].crc);
      Settings migrated=raw;migratePressureScale(migrated);
      if (migrated.target_max_mmh2o==requested_target && raw.pressure_limit_mmh2o==prior.pressure_limit_mmh2o) {
        next.target_max_mmh2o=raw.target_max_mmh2o;
        next.display_max_mmh2o=raw.display_max_mmh2o;
      }
    }
  } else priorL=legacySettingsProjection(prior,Settings());
 }
 uint8_t bytes[kSettingsMaxFileSize],back[kSettingsMaxFileSize];size_t length=0;
 const size_t n=encodeSettings(priorL,bytes,sizeof(bytes));
 if(!n){result.io_error=true;return finish();}
 const bool prepared=kv_.write("pid_prev",bytes,n)&&kv_.read("pid_prev",back,sizeof(back),&length)&&length==n&&!memcmp(bytes,back,n);
 if(!prepared){result.io_error=true;recoverPidRollback(&priorL);return finish();}
 if((permit&&!permit(context))||!saveRaw(&next,permit,context)){
  result.io_error=(!permit||permit(context));
  if(!recoverPidRollback(&priorL))result.io_error=true;
  return finish();
 }
 // Main118 N1: before the commit point, the loader WITHOUT the journal must already select exactly `next`: the new record, with its own
 // PCRX binding when it needs one and with none otherwise. Any other binder (a stale sidecar of the same generation and projected
 // bytes, an ambiguous pair, an unreadable key) refuses the commit here; the rollback then removes it. It can no longer surface only
 // after the journal erase, nor be selected by a power cut between that erase and a post-commit rollback.
 {Slot slots[2];readSlot(kv_,0,&slots[0]);readSlot(kv_,1,&slots[1]);
  const int a=(slots[0].uncertain||slots[1].uncertain)?-1:pickActive(slots);
  Settings eff;uint8_t bound=kRsUnknown,ebound=kEsUnknown;
  if(a>=0){eff=slots[a].s;bound=applyRangeSidecar(kv_,&eff,slots[a].crc);ebound=applyEscSidecar(kv_,&eff,slots[a].ccrc);}
  // Main121: every Main121 save writes the new record's PCEX binder; the loader without the journal must select it (kEsApplied)
  if(a<0||!sameEffective(eff,next)||bound!=(settingsNeedRangeSidecar(next)?kRsApplied:kRsNone)||ebound!=kEsApplied){
   result.io_error=true;recoverPidRollback(&priorL);return finish();
  }
  // Main118 N4 (review-n3 R3-1): no commit leaves a PCRX key that binds neither the prior (journal bytes) nor the new record. A binder of
  // any other record (one lost with both settings slots, an uncommitted candidate whose journal old firmware removed, a record old
  // firmware overwrote) could otherwise be re-bound by a later save at its generation -- for example the post-restart high commit
  // followed by one ordinary 0.1.17 reset. Each such key is erased and must read back absent or bound to the prior / new record; an
  // unreadable key or a failed erase refuses the commit (rollback, journal kept until its own census succeeds), before admission.
  {const uint32_t prior_crc=crc32(bytes,n);
   auto held=[&](int index)->int{   // 1 absent or bound to the prior / new record, 0 other bytes, -1 unreadable
    const int p=sidecarState(kv_,index,priorL.generation,prior_crc);if(p<0)return -1;if(p<2)return 1;
    const int q=sidecarState(kv_,index,slots[a].s.generation,slots[a].crc);return q<0?-1:(q<2?1:0);};
   for(int index=0;index<2;++index){
    int state=held(index);
    if(state==0){kv_.erase(kRangeSidecarKey[index]);state=held(index);}
    if(state!=1){result.io_error=true;recoverPidRollback(&priorL);return finish();}
   }}
  // Main121: the same census for the PCEX keys (binders of the prior -- the journal bytes -- or of the new record only)
  {const uint32_t prior_ccrc=contentCrc(bytes,n);
   auto held=[&](int index)->int{
    const int p=escKeyState(kv_,index,priorL.generation,prior_ccrc);if(p<0)return -1;if(p<2)return 1;
    const int q=escKeyState(kv_,index,slots[a].s.generation,slots[a].ccrc);return q<0?-1:(q<2?1:0);};
   for(int index=0;index<2;++index){
    int state=held(index);
    if(state==0){kv_.erase(kEscSidecarKey[index]);state=held(index);}
    if(state!=1){result.io_error=true;recoverPidRollback(&priorL);return finish();}
   }}
  }
 // SOURCE-OWNED FINAL COMMIT ADMISSION: exactly one atomic owner callback,
 // immediately before handing journal removal to the backend. Not durability.
 if(admit&&!admit(context)){
  if(!recoverPidRollback(&priorL))result.io_error=true;
  return finish();
 }
 result.admitted=true;
 if(!kv_.erase("pid_prev")){
  result.io_error=true;recoverPidRollback(&priorL);return finish();
 }
 // Validate the actual loader selection after the backend returns. STOP after
 // admission cannot undo it; I/O/readback uncertainty still cannot mean SAVED.
 result.selection=selected();
 if(result.selection!=SettingsSelection::Committed){
  result.io_error=true;recoverPidRollback(&priorL);return finish();
 }
 publish();   // Main121: the committed record's own PCEX binder was selected above
 return result;
}
bool SettingsStore::saveRaw(Settings* s,bool (*permit)(void*),void* context) {
  if(permit&&!permit(context))return false;
  if (!s || !settingsInRange(*s)) return false;
  Slot sl[2];
  readSlot(kv_, 0, &sl[0]);
  readSlot(kv_, 1, &sl[1]);
  const int act = pickActive(sl);
  const int target = (act == 0) ? 1 : 0;                       // 비활성 슬롯 (없으면 A)
  Settings n = *s;
  // Main118 N2/N3 -- generation of a candidate that needs a PCRX sidecar. Old firmware (source117) knows nothing of PCRX: it removes the
  // shared pid_prev journal on its own next save and always writes active+1, and with no valid record it restarts at generation 1 -- each
  // time possibly re-emitting the exact projected bytes some 118 sidecar binds. A sidecar-bearing candidate therefore jumps 2^29 ahead, or
  // 2^30 ahead where +2^29 would wrap into [0, 2^29); every other candidate +1. Every jump is a multiple of 2^29, so a +1 save (117, or a
  // 118 compatible save) lands on the generation of a sidecar whose save never committed (failed erase, power cut, STOP) only when the +1
  // saves since number a nonzero multiple of 2^29 -- otherwise that record is itself a 118 high commit, guarded by the pre-commit selection
  // check in savePidResult. No sidecar-bearing record lies in [0, 2^29), so after a restart from no valid record (both slots lost, or
  // 117's low-level SettingsStore::reset(), which has no production caller) +1 saves alone reach a pre-restart sidecar generation only
  // after >= 2^29-1 saves. A 118 high commit after the restart jumps into that region (review-n3 R3-1), so this distance is no bound by
  // itself: the N4 commit census in savePidResult removes every binder of a record other than the prior / new one at each 118 commit,
  // or refuses the commit. Wrap-safe A/B order holds (distance <= 2^30 < 2^31); every other consumer compares generations for equality
  // only. Finite bounds, not impossibility claims.
  const uint32_t base = act >= 0 ? sl[act].s.generation : s->generation;
  if (settingsNeedRangeSidecar(*s)) {
    n.generation = base + 0x20000000u;
    if (n.generation < 0x20000000u) n.generation = base + 0x40000000u;   // never into [0, 2^29): lands in [2^29, 2^30)
  } else {
    n.generation = base + 1u;                                  // wrap 허용
  }

  uint8_t buf[kSettingsMaxFileSize];
  // Main118: the slot gets the legacy projection (current values an old reader accepts, else the active record's last compatible ones)
  const Settings legacy = legacySettingsProjection(n, act >= 0 ? sl[act].s : Settings());
  const size_t len = encodeSettings(legacy, buf, sizeof buf);  // R22J171: the current encoder's returned size
  if (!len) return false;
  const char* key = kSlotKey[target];
  if(permit&&!permit(context))return false;
  if (settingsNeedRangeSidecar(n)) {
    // The exact range values go to this slot's PCRX key FIRST, bound to the record about to be written (generation + CRC of its bytes).
    // A failure here, or of the record write below, leaves the active slot and its own sidecar untouched.
    uint8_t sc[kRangeSidecarSize], scb[kRangeSidecarSize + 4]; size_t scn = 0;
    if (!encodeRangeSidecar(n.generation, crc32(buf, len), n, sc, sizeof sc)) return false;
    int keep = -1;                                            // Main118 N1: the key holding the active record's own sidecar
    for (int i = 0; act >= 0 && i < 2 && keep < 0; ++i) {
      const int st = sidecarState(kv_, i, sl[act].s.generation, sl[act].crc);
      if (st < 0) return false;                                // unreadable: cannot tell which key is safe to write
      if (st == 1) keep = i;
    }
    const char* sckey = kRangeSidecarKey[keep >= 0 ? 1 - keep : target];
    const bool scok = kv_.write(sckey, sc, sizeof sc) && kv_.read(sckey, scb, sizeof scb, &scn) && scn == sizeof sc && !memcmp(sc, scb, sizeof sc);
    if (!scok) { kv_.erase(sckey); return false; }
    if(permit&&!permit(context))return false;
  }
  {
    // Main121: the escape values of this record go to the PCEX key that does NOT hold the active record's binder, BEFORE the record,
    // bound to it (generation + content CRC of the bytes about to be written). Always written: a Main121 record never relies on the
    // legacy fallback. A failure here, or of the record write below, leaves the active slot and its own binder untouched.
    uint8_t ec[kEscSidecarSize], ecb[kEscSidecarSize + 4]; size_t ecn = 0;
    if (!encodeEscSidecar(n.generation, contentCrc(buf, len), n, ec, sizeof ec)) return false;
    int keep = -1;
    for (int i = 0; act >= 0 && i < 2 && keep < 0; ++i) {
      const int st = escKeyState(kv_, i, sl[act].s.generation, sl[act].ccrc);
      if (st < 0) return false;
      if (st == 1) keep = i;
    }
    const char* eckey = kEscSidecarKey[keep >= 0 ? 1 - keep : target];
    const bool ecok = kv_.write(eckey, ec, sizeof ec) && kv_.read(eckey, ecb, sizeof ecb, &ecn) && ecn == sizeof ec && !memcmp(ec, ecb, sizeof ec);
    if (!ecok) { kv_.erase(eckey); return false; }
    if(permit&&!permit(context))return false;
  }
  bool ok = kv_.write(key, buf, len);
  if(permit&&!permit(context))ok=false;
  if (ok) {                                                    // 검증 읽기: 바이트 동일 + 디코드 OK
    uint8_t rb[kSlotCap];
    size_t rn = 0;
    ok = kv_.read(key, rb, sizeof rb, &rn) && rn == len && memcmp(rb, buf, rn) == 0 &&
         decodeSettings(rb, rn, nullptr) == DecodeResult::Ok;
  }
  if(permit&&!permit(context))ok=false;
  if (!ok) {
    kv_.erase(key);          // best effort only: verified prior journal, NOT CRC, owns failed-commit recovery
    return false;
  }
  s->generation = n.generation;
  return true;
}

bool SettingsStore::reset() {
  if(!recoverPidRollback())return false;
  kv_.erase(kSlotKey[0]);
  kv_.erase(kSlotKey[1]);
  kv_.erase(kRangeSidecarKey[0]);   // Main118: a sidecar can only bind its own record (generation + CRC); erased with the records anyway
  kv_.erase(kRangeSidecarKey[1]);
  kv_.erase(kEscSidecarKey[0]);     // Main121: likewise the escape binders
  kv_.erase(kEscSidecarKey[1]);
  esc_state_.store(kEsDefaults);
  Slot sl[2];
  readSlot(kv_, 0, &sl[0]);
  readSlot(kv_, 1, &sl[1]);
  return sl[0].res != DecodeResult::Ok && sl[1].res != DecodeResult::Ok;
}

FileResult ProgramStore::newName(const char* dir,const char* name){
 if(!safeComponent(name)||!name[0]||(dir&&dir[0]&&!safeComponent(dir)))return FileResult::BadName;
 if(!fs_.present())return FileResult::NoSd;
 char p[kPathMax];if(!path(p,sizeof(p),dir,name,".pcp"))return FileResult::BadName;
 return fs_.exists(p)?FileResult::Exists:FileResult::Ok;
}
FileResult ProgramStore::makeFolder(const char* dir,const char* name){
 if((dir&&dir[0])||!name||!safeComponent(name)||!name[0])return FileResult::BadName;
 if(!fs_.present())return FileResult::NoSd;
 char p[kPathMax];if(!path(p,sizeof(p),nullptr,name,""))return FileResult::BadName;
 if(fs_.exists(p))return FileResult::Exists;
 return fs_.mkdir(p)?FileResult::Ok:FileResult::Io;
}
// ====================================================================== 프로그램 파일
namespace {


inline bool nameChar(uint8_t c) {
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
}

// 디스크 이름 필드(25바이트): 1..24 자 [A-Za-z0-9_-], NUL 종료, 이후 전부 0 (정규형).
bool nameFieldValid(const uint8_t* f) {
  size_t n = 0;
  while (n < kNameField && f[n] != 0) n++;
  if (n == 0 || n > kNameMax) return false;
  for (size_t i = 0; i < n; i++) if (!nameChar(f[i])) return false;
  for (size_t i = n; i < kNameField; i++) if (f[i] != 0) return false;
  return true;
}

}  // namespace

size_t encodeProgram(const ProgramData& p, uint8_t* out, size_t cap) {
  if (!out || cap < kProgramFileSize || !validateProgram(p,kPressureCeilMmH2O,nullptr)) return 0;
  PreparedProgram prepared;
  if (!prepareProgram(p,prepared)) return 0;
  const ProgramMeta& m = p.meta;
  Wr w(out); putHeader(w,"PCPG",kProgramVersion,kProgramPayload);
  for (int i = 0; i < kNameMax+1; ++i) w.u8(i < (int)strlen(m.name) ? (uint8_t)m.name[i] : 0);
  w.u32(m.duration_ds); w.u32(m.delay_ds); w.u8(m.source); w.u8(p.count);
  w.u8(m.start_hour); w.u8((uint8_t)m.dir); w.u16(m.travel_deg); w.u8((uint8_t)m.wave_dir);
  w.f32(m.smooth_pct); w.f32(m.wave_lo); w.f32(m.wave_hi);
  w.f32(m.wave_start_clock); w.f32(m.wave_end_clock); w.f32(m.wave_support);
  for (int i = 0; i < kMaxKnots; ++i) {
    w.f32(i < p.count ? p.time[i] : 0); w.f32(i < p.count ? p.pressure[i] : 0);
  }
  appendCrc(out,kProgramFileSize); return kProgramFileSize;
}
DecodeResult decodeProgram(const uint8_t* in, size_t len, ProgramData* out) {
  DecodeResult fr = checkFrame(in,len,"PCPG",kProgramVersion,kProgramPayload);
  if (fr != DecodeResult::Ok) return fr;
  Rd r(in+kHdr);
  if (!nameFieldValid(r.p)) return DecodeResult::BadRange;
  ProgramData q; ProgramMeta& m = q.meta;
  memcpy(m.name,r.p,kNameField); r.p += kNameField;
  m.duration_ds = r.u32(); m.delay_ds = r.u32(); m.source = r.u8(); q.count = r.u8();
  m.knot_count = m.source == 1 ? q.count : 0;
  m.start_hour = r.u8(); m.dir = (int8_t)r.u8(); m.travel_deg = r.u16(); m.wave_dir = (int8_t)r.u8();
  m.smooth_pct = r.f32(); m.wave_lo = r.f32(); m.wave_hi = r.f32();
  m.wave_start_clock = r.f32(); m.wave_end_clock = r.f32(); m.wave_support = r.f32();
  for (int i = 0; i < kMaxKnots; ++i) {
    q.time[i] = r.f32(); q.pressure[i] = r.f32();
    if (i >= q.count && (q.time[i] != 0 || q.pressure[i] != 0)) return DecodeResult::BadRange;
    if (m.source == 1 && i < q.count) m.knots[i] = q.pressure[i];
  }
  PreparedProgram prepared;
  if (!validateProgram(q,kPressureCeilMmH2O,nullptr) || !prepareProgram(q,prepared)) return DecodeResult::BadRange;
  q.valid = true;
  if (out) *out = q;
  return DecodeResult::Ok;
}

// ---------------------------------------------------------------- ProgramStore
namespace {

const uint64_t kFreeMargin = 512;           // 저장 전 여유 공간 요구: 파일 길이 + 이 값
const int kScanChunk = 8;                   // Fs::list 한 번에 받는 항목 수 (FsEntry 40 B x 8 = 320 B)
const int kScanMax = 4096;                  // 한 폴더 스캔 상한(오동작 Fs 보호)
const int kWin = 16;                        // list 정렬 창 (ProgramEntry x 16 ~ 0.5 KB)

bool buildDirPath(char* out, size_t cap, const char* full) {   // full 을 그대로 복사(길이 검사)
  size_t n = strlen(full);
  if (n + 1 > cap) return false;
  memcpy(out, full, n + 1);
  return true;
}

// "/a/b/c" 의 각 접두 폴더를 mkdir (이미 있으면 Fs 가 true).
bool mkdirs(Fs& fs, const char* full) {
  char tmp[kPathMax];
  if (!buildDirPath(tmp, sizeof tmp, full)) return false;
  for (size_t i = 1; tmp[i] != 0; i++) {
    if (tmp[i] == '/') {
      tmp[i] = 0;
      if (!fs.mkdir(tmp)) return false;
      tmp[i] = '/';
    }
  }
  return fs.mkdir(tmp);
}

FileResult failClass(Fs& fs, size_t need) {
  if (!fs.present()) return FileResult::NoSd;
  if (need != 0 && fs.freeBytes() < (uint64_t)need + kFreeMargin) return FileResult::Full;
  return FileResult::Io;
}

typedef void (*EntryFn)(void*, const FsEntry&);

bool scanDir(Fs& fs, const char* dirpath, EntryFn fn, void* ctx) {
  FsEntry chunk[kScanChunk];
  int off = 0;
  for (int guard = 0; guard < kScanMax / kScanChunk + 4; guard++) {
    int total = 0;
    const int n = fs.list(dirpath, off, chunk, kScanChunk, &total);
    if (n < 0) return false;
    for (int i = 0; i < n; i++) fn(ctx, chunk[i]);
    off += n;
    if (n == 0 || off >= total) break;
  }
  return true;
}

struct ListCtx {
  Fs* fs;
  const char* dirpath;
  bool allow_dirs;
  bool window_mode;
  int count;
  bool have_lb;
  bool lb_dir;
  char lb_name[kNameMax + 1];
  ProgramEntry win[kWin];
  int nwin;
};

inline int cmpKey(bool a_dir, const char* a, bool b_dir, const char* b) {
  if (a_dir != b_dir) return a_dir ? -1 : 1;       // 폴더 먼저
  return strcmp(a, b);
}

// 목록에 보일 항목이면 true 와 pe 를 채움. 규칙은 docs/STORAGE.md "목록 필터".
bool classify(ListCtx* c, const FsEntry& e, ProgramEntry* pe) {
  size_t l = 0;
  while (l < sizeof e.name && e.name[l] != 0) l++;
  if (l == sizeof e.name) return false;                     // 종료 안 된 이름
  if (e.is_dir) {
    if (!c->allow_dirs || !ProgramStore::safeComponent(e.name)) return false;
    memset(pe->name, 0, sizeof pe->name);
    memcpy(pe->name, e.name, l);
    pe->is_dir = true;
    pe->size = 0;
    return true;
  }
  if (l <= 4 || l - 4 > (size_t)kNameMax) return false;
  const char* ext = e.name + l - 4;
  const bool isPcp = strcmp(ext, ".pcp") == 0;
  const bool isBak = strcmp(ext, ".bak") == 0;
  if (!isPcp && !isBak) return false;                       // .tmp/숨김/기타 제외
  char base[kNameMax + 1];
  memcpy(base, e.name, l - 4);
  base[l - 4] = 0;
  if (!ProgramStore::safeComponent(base)) return false;
  if (isBak) {                                              // 고아 .bak: 같은 이름 .pcp 가 없을 때만 (복구 대기)
    char fin[kPathMax];
    const size_t dl = strlen(c->dirpath);
    if (dl + 1 + (l - 4) + 4 + 1 > sizeof fin) return false;
    memcpy(fin, c->dirpath, dl);
    fin[dl] = '/';
    memcpy(fin + dl + 1, base, l - 4);
    memcpy(fin + dl + 1 + (l - 4), ".pcp", 5);
    if (c->fs->exists(fin)) return false;
  }
  memset(pe->name, 0, sizeof pe->name);
  memcpy(pe->name, base, l - 4);
  pe->is_dir = false;
  pe->size = e.size;
  return true;
}

void onEntry(void* vc, const FsEntry& e) {
  ListCtx* c = static_cast<ListCtx*>(vc);
  ProgramEntry pe;
  if (!classify(c, e, &pe)) return;
  if (!c->window_mode) { c->count++; return; }
  if (c->have_lb && cmpKey(pe.is_dir, pe.name, c->lb_dir, c->lb_name) <= 0) return;   // 이전 창 이하
  int pos = c->nwin;
  while (pos > 0 && cmpKey(pe.is_dir, pe.name, c->win[pos - 1].is_dir, c->win[pos - 1].name) < 0) pos--;
  if (pos >= kWin) return;                                  // 창 밖(더 큼)
  const int last = (c->nwin < kWin) ? c->nwin : kWin - 1;   // 창이 차면 마지막(가장 큰) 항목 탈락
  for (int i = last; i > pos; i--) c->win[i] = c->win[i - 1];
  c->win[pos] = pe;
  if (c->nwin < kWin) c->nwin++;
}

}  // namespace

bool ProgramStore::safeComponent(const char* s) {
  if (!s) return false;
  size_t n = 0;
  for (; s[n] != 0; n++) {
    if (n >= (size_t)kNameMax) return false;
    if (!nameChar((uint8_t)s[n])) return false;
  }
  return n > 0;
}

bool ProgramStore::path(char* out, size_t cap, const char* dir, const char* name, const char* ext) const {
  if (!out || cap == 0) return false;
  out[0] = 0;
  if (!root_ || root_[0] != '/' || strstr(root_, "..") != nullptr) return false;
  size_t rl = strlen(root_);
  while (rl > 1 && root_[rl - 1] == '/') rl--;
  size_t pos = 0;
  if (rl > 1) {
    if (rl + 1 > cap) return false;
    memcpy(out, root_, rl);
    pos = rl;
  }
  const bool has_dir = dir != nullptr && dir[0] != 0;
  if (has_dir) {
    if (!safeComponent(dir)) return false;
    const size_t l = strlen(dir);
    if (pos + 1 + l + 1 > cap) return false;
    out[pos++] = '/';
    memcpy(out + pos, dir, l);
    pos += l;
  }
  if (name != nullptr) {
    if (!safeComponent(name)) return false;
    const size_t l = strlen(name);
    if (pos + 1 + l + 1 > cap) return false;
    out[pos++] = '/';
    memcpy(out + pos, name, l);
    pos += l;
    if (ext != nullptr) {
      const size_t el = strlen(ext);
      if (pos + el + 1 > cap) return false;
      memcpy(out + pos, ext, el);
      pos += el;
    }
  }
  if (pos == 0) {
    if (cap < 2) return false;
    out[pos++] = '/';
  }
  out[pos] = 0;
  return true;
}

FileResult ProgramStore::save(const ProgramData& p, const char* dir, bool overwrite) {
  const char* name = p.meta.name;
  char fin[kPathMax], tmp[kPathMax], bak[kPathMax], dpath[kPathMax];
  if (!path(fin, sizeof fin, dir, name, ".pcp") || !path(tmp, sizeof tmp, dir, name, ".tmp") ||
      !path(bak, sizeof bak, dir, name, ".bak") || !path(dpath, sizeof dpath, dir, nullptr, nullptr)) {
    return FileResult::BadName;
  }
  if (!fs_.present()) return FileResult::NoSd;
  const size_t len = encodeProgram(p, buf_, sizeof buf_);
  if (len == 0) return FileResult::Io;                      // 범위 밖/손상 데이터: 파일을 만들지 않는다

  bool have_fin = fs_.exists(fin);
  bool have_bak = fs_.exists(bak);
  if (!overwrite && (have_fin || have_bak)) return FileResult::Exists;      // 아무것도 건드리지 않음
  // Pre-existing staging leaf (e.g. the only copy left by an interrupted save, or foreign bytes): never truncate, rename or
  // remove it, with or without overwrite. Checked before .bak recovery so a refusal touches nothing. Every later
  // fs_.remove(tmp) below therefore removes only the tmp this call created.
  if (fs_.exists(tmp)) return FileResult::Io;
  if (fs_.freeBytes() < (uint64_t)len + kFreeMargin) return failClass(fs_, len);
  if (!fs_.exists(dpath) && !mkdirs(fs_, dpath)) return failClass(fs_, 0);

  // 이전 저장이 전원 차단으로 끊긴 흔적 정리 (원본 보호가 우선: 원본이 없을 때만 .bak 를 되살림)
  if (!have_fin && have_bak) {
    if (!fs_.rename(bak, fin)) return failClass(fs_, 0);
    have_fin = true;
    have_bak = false;
  } else if (have_fin && have_bak) {
    if (!fs_.remove(bak)) return failClass(fs_, 0);          // 오래된 .bak (이미 새 파일이 확정된 뒤의 잔재)
  }

  // 1) 임시 파일 쓰기
  if (!fs_.writeAll(tmp, buf_, len)) {
    fs_.remove(tmp);
    return failClass(fs_, len);
  }
  // 2) 읽기 검증: 바이트 동일 + 디코드 OK
  size_t n = 0;
  if (!fs_.readAll(tmp, vbuf_, sizeof vbuf_, &n) || n != len || memcmp(buf_, vbuf_, len) != 0 ||
      decodeProgram(vbuf_, n, nullptr) != DecodeResult::Ok) {
    fs_.remove(tmp);
    return fs_.present() ? FileResult::Io : FileResult::NoSd;
  }
  // 3) 확정. 원본은 검증된 tmp 가 있을 때만, 그리고 삭제가 아니라 .bak 로 옮긴 뒤 교체한다.
  if (!have_fin) {
    if (!fs_.rename(tmp, fin)) {
      fs_.remove(tmp);
      return failClass(fs_, 0);
    }
    return FileResult::Ok;
  }
  if (!fs_.rename(fin, bak)) {                              // 원본은 그대로 (이동 실패)
    fs_.remove(tmp);
    return failClass(fs_, 0);
  }
  if (!fs_.rename(tmp, fin)) {
    const bool restored = fs_.rename(bak, fin);             // 원본 복원
    if (restored) fs_.remove(tmp);                          // 복원 실패 시 tmp/.bak 둘 다 남겨 다음 접근에서 복구
    return failClass(fs_, 0);
  }
  fs_.remove(bak);                                          // 실패해도 무해 (다음 save 가 정리, 목록/로드는 .pcp 우선)
  return FileResult::Ok;
}

FileResult ProgramStore::load(const char* dir, const char* name, ProgramData* out) {
  char fin[kPathMax], bak[kPathMax];
  if (!out) return FileResult::Io;
  if (!safeComponent(name) || !path(fin, sizeof fin, dir, name, ".pcp") || !path(bak, sizeof bak, dir, name, ".bak")) {
    return FileResult::BadName;
  }
  if (!fs_.present()) return FileResult::NoSd;
  const char* use = fin;
  if (!fs_.exists(fin)) {
    if (!fs_.exists(bak)) return fs_.present() ? FileResult::NotFound : FileResult::NoSd;
    use = bak;                                              // 교체 도중 끊긴 저장: 이전 원본 (읽기 전용 복구)
  }
  size_t n = 0;
  if (!fs_.readAll(use, buf_, sizeof buf_, &n)) return fs_.present() ? FileResult::Corrupt : FileResult::NoSd;
  if (decodeProgram(buf_, n, out) != DecodeResult::Ok) return FileResult::Corrupt;
  // 파일 이름이 정체성: 카드에서 파일명을 바꿨어도 메모리의 이름은 파일명과 일치시킨다.
  memset(out->meta.name, 0, sizeof out->meta.name);
  memcpy(out->meta.name, name, strlen(name));
  out->valid = true;
  return FileResult::Ok;
}

FileResult ProgramStore::remove(const char* dir, const char* name) {
  char fin[kPathMax], tmp[kPathMax], bak[kPathMax];
  if (!safeComponent(name) || !path(fin, sizeof fin, dir, name, ".pcp") || !path(tmp, sizeof tmp, dir, name, ".tmp") ||
      !path(bak, sizeof bak, dir, name, ".bak")) {
    return FileResult::BadName;
  }
  if (!fs_.present()) return FileResult::NoSd;
  const bool have_fin = fs_.exists(fin), have_bak = fs_.exists(bak);
  if (!have_fin && !have_bak) return fs_.present() ? FileResult::NotFound : FileResult::NoSd;
  // .bak 먼저: 실패해도 .pcp 가 남아 있어 데이터 손실/부활이 없다 (.pcp 를 먼저 지우면 .bak 가 되살아남).
  if (have_bak && !fs_.remove(bak)) return failClass(fs_, 0);
  if (have_fin && !fs_.remove(fin)) return failClass(fs_, 0);
  if (fs_.exists(tmp)) fs_.remove(tmp);                     // 잔여 임시 파일(있으면)
  return FileResult::Ok;
}

int ProgramStore::list(const char* dir, int offset, ProgramEntry* out, int max, int* total) {
  if (total) *total = 0;
  const bool has_dir = dir != nullptr && dir[0] != 0;
  char dpath[kPathMax];
  if (!path(dpath, sizeof dpath, dir, nullptr, nullptr)) return 0;       // 잘못된 폴더 이름: 빈 목록
  if (!fs_.present()) return -1;
  if (!fs_.exists(dpath)) return 0;                         // 아직 폴더가 없음 = 빈 목록
  if (offset < 0) offset = 0;

  ListCtx c;
  c.fs = &fs_;
  c.dirpath = dpath;
  c.allow_dirs = !has_dir;                                  // 폴더는 1단계만
  c.window_mode = false;
  c.count = 0;
  c.have_lb = false;
  c.lb_dir = false;
  c.lb_name[0] = 0;
  c.nwin = 0;
  if (!scanDir(fs_, dpath, onEntry, &c)) return fs_.present() ? 0 : -1;
  if (total) *total = c.count;
  if (!out || max <= 0 || offset >= c.count) return 0;

  const int want_end = (offset + max < c.count) ? offset + max : c.count;
  int rank = 0, filled = 0;
  c.window_mode = true;
  while (rank < want_end) {
    c.nwin = 0;
    if (!scanDir(fs_, dpath, onEntry, &c)) return fs_.present() ? filled : -1;
    if (c.nwin == 0) break;                                 // 스캔 도중 목록이 줄었음
    for (int i = 0; i < c.nwin && rank < want_end; i++, rank++) {
      if (rank >= offset) out[filled++] = c.win[i];
    }
    c.have_lb = true;
    c.lb_dir = c.win[c.nwin - 1].is_dir;
    memcpy(c.lb_name, c.win[c.nwin - 1].name, sizeof c.lb_name);
  }
  return filled;
}

// ====================================================================== R322 model-metadata sidecar
namespace {
struct Pk322 {
  uint8_t b[64]; size_t n = 0;
  void u8(uint8_t v) { if (n < sizeof b) b[n++] = v; }
  void u16(uint16_t v) { u8((uint8_t)v); u8((uint8_t)(v >> 8)); }
  void u32(uint32_t v) { u16((uint16_t)v); u16((uint16_t)(v >> 16)); }
  void f32(float v) { uint32_t x; memcpy(&x, &v, 4); u32(x); }
};
uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t rd32(const uint8_t* p) { return (uint32_t)rd16(p) | ((uint32_t)rd16(p + 2) << 16); }
}  // namespace

uint32_t modelTupleId322(const Settings& s, uint8_t mode) {
  Pk322 k;
  k.u8(mode);
  if (mode == 0) {
    const PidConfig& c = s.pid; k.u8(c.valid ? 1 : 0); k.f32(c.kp); k.f32(c.ki); k.f32(c.kd); k.f32(c.gain); k.f32(c.tau_s); k.f32(c.dead_s); k.u32((uint32_t)c.wait_ms);
  } else {
    const SpeedConfig& c = s.spd; k.u8(c.valid ? 1 : 0); k.f32(c.kp); k.f32(c.ki); k.f32(c.kd); k.f32(c.gain); k.f32(c.tau_s); k.f32(c.dead_s);
    k.u16(c.open_us); k.u16(c.close_us); k.u8(c.model_origin); k.u8(s.spd_off);
  }
  return crc32(k.b, k.n);
}

MetaStatus322 readMeta322(KvStore& kv, const Settings& core, uint8_t mode, ModelMeta322* out, uint8_t* ver) {
  if (out) *out = ModelMeta322();
  if (ver) *ver = 0;
  if (mode > 1) return MetaStatus322::Unknown;
  uint8_t b[kMetaLen322 + 8]; size_t len = (size_t)-1;
  const bool read_ok = kv.read(kMetaKey322, b, sizeof b, &len);
  if (len == 0) return read_ok ? MetaStatus322::Torn : MetaStatus322::Absent;   // actual PrefStore reports NOT_FOUND as false + len=0
  if (!read_ok) return len > sizeof b && len != (size_t)-1 ? MetaStatus322::Torn : MetaStatus322::Unknown;
  if (len < 5 || memcmp(b, "PCMS", 4) != 0) return MetaStatus322::Torn;
  if (ver) *ver = b[4];
  if (b[4] != kMetaVer322) return MetaStatus322::VersionUnknown;
  if (len != kMetaLen322 || crc32(b, kMetaLen322 - 4) != rd32(b + kMetaLen322 - 4)) return MetaStatus322::Torn;
  const uint8_t* e = b + 5 + 17 * mode;
  if (e[0] != 1) return MetaStatus322::Absent;
  if (rd32(e + 1) != modelTupleId322(core, mode) || rd32(e + 5) != core.generation) return MetaStatus322::TupleMismatch;
  if (out) { out->end = e[9]; out->meas = rd16(e + 10); out->quality = rd16(e + 12); out->reasons = rd16(e + 14); out->manual = e[16]; }
  return MetaStatus322::Valid;
}

bool writeMeta322(KvStore& kv, const Settings& core, uint8_t mode, const ModelMeta322& m) {
  if (mode > 1) return false;
  uint8_t old[kMetaLen322 + 8]; size_t len = (size_t)-1;
  const bool keep = kv.read(kMetaKey322, old, sizeof old, &len) && len == kMetaLen322 && memcmp(old, "PCMS", 4) == 0 &&
                    old[4] == kMetaVer322 && crc32(old, kMetaLen322 - 4) == rd32(old + kMetaLen322 - 4);
  Pk322 k;
  k.u8('P'); k.u8('C'); k.u8('M'); k.u8('S'); k.u8(kMetaVer322);
  for (uint8_t i = 0; i < 2; ++i) {
    if (i == mode) {
      k.u8(1); k.u32(modelTupleId322(core, mode)); k.u32(core.generation); k.u8(m.end); k.u16(m.meas); k.u16(m.quality); k.u16(m.reasons); k.u8(m.manual);
    } else if (keep) {
      for (int j = 0; j < 17; ++j) k.u8(old[5 + 17 * i + j]);
    } else {
      for (int j = 0; j < 17; ++j) k.u8(0);
    }
  }
  k.u32(crc32(k.b, k.n));
  if (k.n != kMetaLen322) return false;
  if (!kv.write(kMetaKey322, k.b, k.n)) return false;
  uint8_t check[kMetaLen322]; size_t got = kMetaLen322 + 1;
  return kv.read(kMetaKey322, check, sizeof check, &got) && got == k.n && !memcmp(check, k.b, k.n);
}

uint8_t settingsWarnings322(const Settings& s) {
  uint8_t w = 0;
  if (s.atm_addr != 0 && s.atm_addr == s.pipe_addr) w |= kSwAtmEqualsPipe;
  return w;
}

}  // namespace pc
