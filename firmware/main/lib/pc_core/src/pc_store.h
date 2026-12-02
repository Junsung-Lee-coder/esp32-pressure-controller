// pc_store.h -- 설정/프로그램 파일 직렬화 + 저장소. 구현은 pc_store.cpp (필수 서명 변경 금지, 추가는 허용).
#pragma once
#include <atomic>
#include "pc_fs.h"
#include "pc_ui_backend.h"   // FileResult
namespace pc {

enum class DecodeResult : uint8_t { Ok = 0, BadSize, BadMagic, BadVersion, BadCrc, BadRange };

uint32_t crc32(const uint8_t* data, size_t len, uint32_t seed = 0);

// 설정: 명시적 little-endian 직렬화(패딩 구조체 덤프 금지), 매직+버전+길이+CRC32.
// 범위 검증 실패 필드는 BadRange (자동 클램프 금지: 손상/비정상 값은 기본값으로 대체하고 알린다).
bool settingsInRange(const Settings& s);
size_t encodeSettings(const Settings& s, uint8_t* out, size_t cap);
DecodeResult decodeSettings(const uint8_t* in, size_t len, Settings* out);

// ---- 추가 선언 (pc_store.cpp 구현자; 기존 서명은 불변) ----
static const size_t kSettingsFileSize = 146;      // "PCSG" v3 총 바이트 (헤더 8 + 페이로드 134 + CRC 4). R21A: v2 110 B / v1 81 B 는 읽기 전용 이전 형식
// R22J171: legacy PCSG v4 adds a 7-byte provenance tail to v3 (153 bytes total).
// These constants describe supported legacy decoding. Current explicit saves use
// the current encoder format and its returned length; use kSettingsMaxFileSize buffers.
static const size_t kSettingsV4FileSize = 153;
// R22J212: legacy PCSG v5 adds a 7-byte reversal tail to v4 (160 bytes total).
// This is a legacy layout definition, not the current encoder's write-selection policy.
static const size_t kSettingsV5FileSize = 160;
static const size_t kSettingsV6FileSize = 166; // v5 + automatic noise_mult f32 + observation_ms u16; no forced rewrite
static const size_t kSettingsV7FileSize = 175; // v6 + min%, Ishare%, response f32, model/delay/law u8x3
static const size_t kSettingsMaxFileSize = kSettingsV7FileSize;
bool settingsV3Representable(const Settings& s);
static const size_t kProgramFileSize = 268; // PCPG v2: header8 + meta64 + 24*(time4+pressure4) + CRC4
// 첫 번째로 범위를 벗어난 필드의 이름(영문 식별자). 모두 정상이면 nullptr. settingsInRange == (이 값 == nullptr).
const char* settingsRangeError(const Settings& s);
// decodeProgram(in, len, nullptr) 은 검증만 수행(출력/큰 스택 없음). decodeSettings 도 out==nullptr 허용.

// Range projection for the App's effective view. Keep the larger of the two
// valid historical values: neither the usable setpoint nor graph range shrinks.
// The archived limit is not an operand. Called after PCSG/PCRX selection.
inline void migratePressureScale(Settings& s) {
  if (s.target_max_mmh2o < s.display_max_mmh2o) s.target_max_mmh2o = s.display_max_mmh2o;
  s.display_max_mmh2o = s.target_max_mmh2o;
}
// ---- PCSG / PCRX rollback compatibility ----
// settingsRangeError / settingsInRange: the runtime, editor and Console range (pressure limit / display max up to 10000 mmH2O).
// legacySettingsRangeError: the pre-118 range of the PCSG record itself (<= 5000 mmH2O). encodeSettings refuses and decodeSettings
// rejects outside it, exactly as every older reader does, so no slot or rollback journal ever holds a record an old firmware rejects.
const char* legacySettingsRangeError(const Settings& s);
bool settingsNeedRangeSidecar(const Settings& s);                                   // any range field above the old ceiling
Settings legacySettingsProjection(const Settings& s, const Settings& base);          // per field: current value if old-valid, else base's
// PCRX v1 sidecar (keys pcrx_a / pcrx_b): the exact range values of a settings record that needed the projection, bound to that record
// by its generation and the CRC32 of its stored bytes. Written before the record in the same save; read only by Main118+.
struct RangeSidecar { uint32_t record_generation = 0, record_crc = 0; float pressure_limit_mmh2o = 0, target_max_mmh2o = 0, display_max_mmh2o = 0; };
static const size_t kRangeSidecarSize = 32;
static const char* const kRangeSidecarKey[2] = {"pcrx_a", "pcrx_b"};
size_t encodeRangeSidecar(uint32_t record_generation, uint32_t record_crc, const Settings& s, uint8_t* out, size_t cap);
bool decodeRangeSidecar(const uint8_t* in, size_t len, RangeSidecar* out);
enum RangeSidecarState : uint8_t { kRsNone = 0, kRsApplied, kRsAmbiguous, kRsInvalid, kRsUnknown };
// Main121 PCEX v1 endpoint-escape sidecar (keys pcex_a / pcex_b): esc_us / esc_ms of ONE settings record, bound to that record by its
// generation AND its content CRC (the record's own stored CRC32 of its body, which differs with every field). The PCSG v7 record and the
// pid_prev journal stay byte-identical to 119; old firmware never reads these keys. Every Main121 save writes the binder of the new
// record before the record itself, the same transaction (pre-commit loader check, commit census, rollback cleanup) as PCRX.
// Anything else -- no key, other bytes, a torn / partial / CRC / out-of-range record, a binder of another record, two differing
// binders, an unreadable key -- yields the LEGACY FALLBACK esc_us 1000 / esc_ms 500 (never a value of another record), reported.
struct EscSidecar { uint32_t record_generation = 0, record_ccrc = 0; uint16_t esc_us = 0, esc_ms = 0; };
static const size_t kEscSidecarSize = 24;
static const char* const kEscSidecarKey[2] = {"pcex_a", "pcex_b"};
size_t encodeEscSidecar(uint32_t record_generation, uint32_t record_ccrc, const Settings& s, uint8_t* out, size_t cap);
bool decodeEscSidecar(const uint8_t* in, size_t len, EscSidecar* out);
enum EscSidecarState : uint8_t { kEsNone = 0, kEsApplied, kEsAmbiguous, kEsUnbound, kEsUnknown, kEsDefaults };
const char* escSidecarStateStr(uint8_t st);   // "sidecar", the reason of the legacy fallback, or (Main122) "factory_defaults_no_record"

// ---- R322 OPTIONAL model-metadata sidecar, beside the UNCHANGED PCSG v7 core record (slots pcs_a / pcs_b, journal pid_prev).
// Old firmware never reads this key (a 301 rollback keeps every calibration and gain: nothing of the core moved here). Missing /
// torn / CRC / unknown version / tuple or generation mismatch is a detailed UNKNOWN status (MetaStatus322) and never changes a
// core calibration or gain. No boot migration, init, erase, backup or profile restore writes it; only an explicit model save does.
// Format v1 (kMetaLen322 bytes): "PCMS" | ver u8 | entry[2] (index = CtlMode: 0 time PID, 1 speed) | CRC32 over the preceding bytes;
// entry = have u8 | tuple id u32 | bound core generation u32 | end u8 | meas u16 | quality u16 | reasons u16 | manual u8.
static const char kMetaKey322[] = "pcmeta322";
static const uint8_t kMetaVer322 = 1;
static const size_t kMetaLen322 = 4 + 1 + 2 * 17 + 4;
// Identity of one mode's saved model tuple (CRC32 of its coefficient/offset fields; provenance and quality excluded).
uint32_t modelTupleId322(const Settings& s, uint8_t mode);
MetaStatus322 readMeta322(KvStore& kv, const Settings& core, uint8_t mode, ModelMeta322* out, uint8_t* ver);
// Read-modify-write of one mode's entry (the other mode's entry is kept byte-for-byte when the record is intact), bound to the
// core's CURRENT tuple and generation: call only after the core save succeeded (a crash between the two leaves a mismatch = UNKNOWN).
bool writeMeta322(KvStore& kv, const Settings& core, uint8_t mode, const ModelMeta322& m);
// R322 (g): save-time WARNINGS (never refusals): bits of SettingsWarn322.
enum SettingsWarn322 : uint8_t { kSwAtmEqualsPipe = 1, kSwJamAtOrAboveTrip = 2 };
uint8_t settingsWarnings322(const Settings& s);


struct SettingsLoadInfo {            // load 진단 (UI: "설정 손상 -> 기본값" 구분용)
  bool defaults_used = true;         // 유효 슬롯 없음
  int active = -1;                   // 선택된 슬롯 0=A 1=B, -1 없음, -2 verified PID rollback journal
  bool present[2] = {false, false};  // 키가 존재(읽힘)
  DecodeResult result[2] = {DecodeResult::BadSize, DecodeResult::BadSize};   // 슬롯별 디코드 결과
  uint8_t range_sidecar = kRsNone;   // Main118: RangeSidecarState of the selected record
  uint8_t esc_sidecar = kEsDefaults; // Main121: EscSidecarState of the selected record (kEsApplied, else the legacy fallback reason)
};

// Admission authorizes only the already verified transaction, never motion.
enum class SettingsSelection : uint8_t { Unknown, Prior, Committed };
struct SettingsSaveResult {
  SettingsSelection selection = SettingsSelection::Unknown;
  bool admitted = false;
  bool io_error = false;
  bool saved() const { return selection==SettingsSelection::Committed&&!io_error; }
};

// 2슬롯(A/B) 세대 저장. 쓰기 도중 전원/실패에도 이전 유효 슬롯 보존.
class SettingsStore {
 public:
  explicit SettingsStore(KvStore& kv) : kv_(kv) {}
  // 유효 슬롯 중 generation 이 큰 것. 둘 다 없거나 손상이면 defaults 로 채우고 defaults_used=true.
  bool load(Settings* out, bool* defaults_used);
  bool save(Settings* s);
  bool saveGuarded(Settings* s,bool (*permit)(void*),void* context);
  bool savePidGuarded(Settings* candidate,const Settings& prior,bool (*permit)(void*),void* context);                    // generation 증가, 비활성 슬롯에 쓴 뒤 검증 읽기
  SettingsSaveResult savePidResult(Settings* candidate,const Settings& prior,
      bool (*permit)(void*),bool (*admit)(void*),void* context);
  bool reset();                              // 두 슬롯 삭제 (성공 = 두 슬롯 모두 더는 유효하지 않음)
  uint8_t escState() const { return esc_state_.load(); }   // Main121: EscSidecarState of the last load / committed save
  // 추가: load 와 동일 + 슬롯별 진단. out/info 는 nullptr 불가.
  bool loadDetailed(Settings* out, SettingsLoadInfo* info);
  // R322 sidecar access through this store's backend (see readMeta322 / writeMeta322)
  MetaStatus322 readMeta322(const Settings& core, uint8_t mode, ModelMeta322* out, uint8_t* ver) { return pc::readMeta322(kv_, core, mode, out, ver); }
  bool writeMeta322(const Settings& core, uint8_t mode, const ModelMeta322& m) { return pc::writeMeta322(kv_, core, mode, m); }
 private:
  KvStore& kv_;
  bool recoverPidRollback(const Settings* known=nullptr);
  bool saveRaw(Settings*,bool (*)(void*),void*);
  std::atomic<uint8_t> esc_state_{kEsDefaults};   // Main121
};

// PCPG v2 only: metadata + <=24 normalized-time/pressure pairs + CRC32. Unknown versions refused.
size_t encodeProgram(const ProgramData& p, uint8_t* out, size_t cap);
DecodeResult decodeProgram(const uint8_t* in, size_t len, ProgramData* out);
static const size_t kProgramFileMax = 2048;

class ProgramStore {
 public:
  ProgramStore(Fs& fs, const char* root = "/pc") : fs_(fs), root_(root) {}
  // path: "/pc/<name>.pcp" 형태가 아닌 '디렉터리 상대 경로' dir + name 으로 분리해 안전 경로 생성.
  FileResult save(const ProgramData& p, const char* dir, bool overwrite);  // tmp 쓰기 -> 읽기 검증 -> 이름변경; 원본 선삭제 금지
  FileResult load(const char* dir, const char* name, ProgramData* out);
  FileResult remove(const char* dir, const char* name);
  int list(const char* dir, int offset, ProgramEntry* out, int max, int* total);   // .pcp 와 폴더만, 확장자 제거
  // 경로 성분 검증: 빈 문자열/".."/구분자/제어문자 거부. dir 은 "" 또는 "sub" 1단계 허용.
  static bool safeComponent(const char* s);
  FileResult newName(const char* dir,const char* name);
  FileResult makeFolder(const char* dir,const char* name);
 private:
  Fs& fs_;
  const char* root_;
  // path: ext 는 ".pcp"/".tmp"/".bak" 처럼 점 포함 리터럴, name==nullptr 이면 디렉터리 경로. dir 은 ""/nullptr/1단계.
  bool path(char* out, size_t cap, const char* dir, const char* name, const char* ext) const;
  // 파일 버퍼: 태스크 스택 금지(268 B x2) 이므로 인스턴스 멤버. => ProgramStore 는 static/전역/힙 1회로만 생성할 것.
  // 스레드 안전하지 않음(단일 태스크에서만 호출).
  uint8_t buf_[kProgramFileSize];
  uint8_t vbuf_[kProgramFileSize];
};

}  // namespace pc
