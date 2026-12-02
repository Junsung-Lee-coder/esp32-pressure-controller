// pc_ui_backend.h -- UI가 장치 로직에 접근하는 유일한 인터페이스.
// 구현: 펌웨어(App 어댑터), 호스트 시험(FakeBackend). 모든 메서드는 UI 태스크에서 호출된다.
// 안전 규칙: stop() 는 항상 즉시 동작하며 어떤 모달/편집/입력 상태와도 무관하다.
#pragma once
#include "pc_types.h"
#include "pc_hal.h"
#include "pc_conn.h"
namespace pc {

enum class FileResult : uint8_t { Ok = 0, NoSd, NotFound, Exists, BadName, Io, Corrupt, Full, Busy };
enum class SetResult : uint8_t { Ok = 0, Range, Busy /*구동 중 변경 불가*/, Io,
  Provisional };   // R22J: a LIMITED Review candidate became the active controller in RAM only (not saved; lost at reboot)

class UiBackend {
 public:
  virtual ~UiBackend() {}
  virtual bool renderEnter() { return true; }
  virtual void renderExit() {}
  virtual uint32_t nowMs() = 0;

  // ---- 읽기 ----
  virtual const Snapshot& snapshot() = 0;
  virtual const Settings& settings() = 0;
  virtual int historyCount() = 0;                              // 0..kHistory (오래된 -> 최신)
  virtual void historyAt(int i, float* pressure, float* target, bool* valid) = 0;
  // Legacy/mock backends without timestamps cannot claim a measured time axis.
  virtual bool historySampleAt(int, float*, float*, bool*, uint32_t*) { return false; }
  virtual const InfoStatus& info() = 0;
  virtual const RemoteStatus& remote() = 0;
  virtual const CalStatus& cal() = 0;
  virtual const ProgramData* program() = 0;                    // 현재 메모리의 프로그램(없으면 nullptr)
  virtual bool programDirty() = 0;                             // 저장 안 된 변경(녹화/편집)
  virtual const char* faultText(Fault f) = 0;                  // 한국어 문구

  // ---- 정지 (항상 최우선, 즉시) ----
  virtual void stop(StopReason why) = 0;
  // Input creation token. Production App checks again under its state lock and at output.
  virtual uint32_t inputEpoch() const { return 0; }
  virtual StartResult startManualAt(float t, uint32_t epoch) {
    return epoch == inputEpoch() ? startManual(t) : StartResult::BadState;
  }
  virtual StartResult startProgramAt(uint32_t epoch) {
    return epoch == inputEpoch() ? startProgram() : StartResult::BadState;
  }
  virtual StartResult jogAt(Dir d, uint16_t ms, uint32_t epoch) {
    return epoch == inputEpoch() ? jog(d, ms) : StartResult::BadState;
  }
  virtual bool ackFault() = 0;                                 // 래치된 오류 해제(자동 재시작 없음)

  // ---- 수동 ----
  virtual StartResult startManual(float target_mmh2o) = 0;     // 목표 압력 유지 시작 (명시적 시작)
  virtual SetResult setTarget(float target_mmh2o) = 0;         // 구동 중 목표 변경(클램프). 정지 중엔 값만 저장.
  virtual StartResult jog(Dir d, uint16_t ms) = 0;             // 짧은 수동 펄스 (명시적 버튼)
  // R22E: the last one-shot drive record and the servo output evidence (register / on-chip pad input; never shaft motion).
  virtual bool jogStatus(JogStatus* out) { (void)out; return false; }
  virtual bool outputEvidence(OutputObs* out) { (void)out; return false; }
  // Main113 Manual direct valve controls (App::valveTravelAt ...; the record is Snapshot::valve). A backend without them drives nothing.
  virtual StartResult valveTravelAt(Dir d, uint32_t epoch, uint32_t* cmd_epoch) { (void)d; (void)epoch; (void)cmd_epoch; return StartResult::BadState; }
  virtual StartResult valveHoldAt(Dir d, uint32_t epoch, uint32_t* id, uint32_t* cmd_epoch) { (void)d; (void)epoch; (void)id; (void)cmd_epoch; return StartResult::BadState; }
  virtual bool valveHoldRenewAt(uint32_t id, uint32_t epoch) { (void)id; (void)epoch; return false; }
  virtual void valveHoldEnd(uint32_t id, bool lost) { (void)id; (void)lost; }   // lost: the GUI saw this touch go stale

  // ---- 프로그램 ----
  virtual int listPrograms(const char* dir, int offset, ProgramEntry* out, int max, int* total) = 0;
  virtual FileResult loadProgram(const char* path) = 0;        // 열기만: 구동 없음
  virtual FileResult saveProgram(const char* path, bool overwrite) = 0;    // 임시 파일 -> 검증 -> 이름 변경
  virtual FileResult deleteProgram(const char* path) = 0;
  virtual ProgramData* editProgram() = 0;                      // 편집용 가변 접근(없으면 새로 만든다), 변경 시 markEdited()
  virtual void markEdited() = 0;
  // R22J176: program publication token. Nonzero; advances on every load / clear / replacement / edit commit / rebuild of the working program, also with identical bytes and
  // name, and never for sensors, settings or STOP. A dialog binds the token of the view it was opened on; editProgramChecked compares it under the SAME lock that takes the
  // one exclusive writer (a UI precheck alone would race a Console load), and refuses 0, a stale token and an unloaded program (it never creates a blank program).
  virtual uint32_t programPublication() = 0;
  virtual const ProgramData* programViewAt(uint32_t* token) = 0;   // the view and its token taken together; nullptr when no program is loaded (the token is still valid)
  virtual ProgramData* editProgramChecked(uint32_t expected) = 0;
  virtual bool rebuildProgram() = 0;                           // meta(노트/파형)로부터 300점 재생성
  virtual void discardProgram() = 0;
  virtual StartResult startProgram() = 0;                      // 준비 -> 딜레이 -> 실행 (명시적 시작)
  virtual void setRemoteArmed(bool armed) = 0;                 // 리모컨 시작 허용(세션 한정)

  // ---- 기록 ----
  virtual StartResult startRecord() = 0;                       // 압력 기록 시작 (구동 없음)
  virtual bool stopRecord() = 0;                               // 300점으로 정리하여 편집 프로그램에 저장. 실패 시 false

  // ---- 설정/보정 ----
  // App requires s.generation from its current snapshot (including zero at wrap).
  // Stale drafts return Busy without writes; use resetSettingsChecked for defaults.
  virtual SetResult applySettings(const Settings& s) = 0;      // 검증 후 저장
  virtual StartResult startCal(CalKind k) = 0;
  virtual StartResult startCalAt(CalKind k, uint32_t epoch) {
    if (epoch != inputEpoch()) return StartResult::BadState;
    return startCal(k);
  }                 // 영점: 10회 신선한 샘플 평균
  virtual void cancelCal() = 0;
  virtual void resetSettings() = 0;
  virtual SetResult resetSettingsChecked(){resetSettings();return SetResult::Ok;}
  // R22B: a by-value copy taken under the owner's lock (message is a static literal, detail is typed by value).
  virtual TuneStatus tune() { return TuneStatus(); }
  virtual StartResult startAutotuneAt(float, uint32_t) { return StartResult::BadState; }
  virtual SetResult applyAutotuneAt(uint32_t) { return SetResult::Busy; }
  virtual bool touchRecoveryEnter() { stop(StopReason::Calibration);return true; }
  virtual void touchRecoveryExit() {}
  virtual FileResult createFolder(const char*,const char*) { return FileResult::Io; }
  virtual FileResult newProgramName(const char*,const char*) { return FileResult::Ok; }
  virtual void programView(bool) {}
  // Core remote START permit with the target the open Manual screen shows (default: the plain view hook).
  virtual void remoteView(bool on, float shown_target) { (void)shown_target; programView(on); }
  // R22J142 Program lifecycle: an explicit GUI open aligns to the program's t = 0 pressure (no clock); the natural-end hold's 확인 re-prepares
  // t = 0 (serial = the lifecycle serial the touch saw at its Down: a touch from another state is refused). Neither ever starts the clock.
  virtual StartResult alignProgramAt(uint32_t) { return StartResult::BadState; }
  virtual bool ackProgramDoneAt(uint32_t, uint32_t) { return false; }
  virtual bool clearExecutionAt(uint32_t) { return false; }
  virtual uint32_t runGeneration() { return 0; }
  virtual bool runTraceAt(int,float*) { return false; }

  // ---- 리모컨 ----
  virtual bool pairOpen() = 0;
  virtual void pairConfirm(bool accept) = 0;
  virtual void pairCancel() = 0;
  virtual bool unpair() = 0;

  // ---- R322 I0 연결 (Wi-Fi(OTA) one-shot / ESP-NOW 리모컨) : App policy gate, then the native ConnPort ----
  virtual ConnResult connRequest(ConnCmd cmd, const char* text, size_t len) { (void)cmd; (void)text; (void)len; return ConnResult::NoPort; }
  virtual void connView(ConnView* out) { if (out) *out = ConnView(); }
  // ---- R322 I0 saved model metadata (optional sidecar) of mode m (0 position, 1 speed); false = not supported ----
  virtual bool modelMeta(uint8_t mode, ModelMeta322* out, MetaStatus322* status) { (void)mode; (void)out; (void)status; return false; }
};

}  // namespace pc
