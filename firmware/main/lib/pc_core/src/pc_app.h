// pc_app.h -- 장치 로직 백엔드: UiBackend 구현. Engine / SettingsStore / ProgramStore / Recorder / History /
// 리모컨 링크(pcr::MainLink)를 묶는다. 포터블 C++11, 힙 없음 (R10B: 조기 응답 trace 블록 TuneTrace 4568 B 는 소유자가 제공 - 펌웨어는 부팅 때 한 번 할당, App/Engine 은 할당하지 않는다). App 은 정적(전역) 객체로 둘 것 (약 35 KB: 녹화기 31 KB 포함).
//
// 스레드/락 모델 (펌웨어 글루 참고):
//   * stop()/Engine::requestStop() 은 락 없이 어디서나 즉시 동작한다 (UI, 콘솔, BLE, 버튼, 오류).
//   * 나머지는 pc::Lock(state_lock) 아래 "짧은 상태 변경"만 한다. 저장소(SD/NVS) I/O 는 항상 락 밖에서
//     사본/스테이징 버퍼로 수행한다 (io_busy_/settings_busy_ 플래그로 중복 진입 차단).
//   * 리모컨 링크(pcr::MainLink)는 스레드 안전하지 않으므로 별도 link_lock 으로 직렬화한다.
//     제어 tick 안의 리모컨 처리는 tryLock 으로만 잡아, UI 가 NVS 를 쓰는 동안 엔진 tick 이 막히지 않게 한다.
//   * 락 순서: state_lock 과 link_lock 을 동시에 잡지 않는다.
#pragma once
#include <atomic>
#include <math.h>
#include "pc_engine.h"
#include "pc_history.h"
#include "pc_recorder.h"
#include "pc_remote.h"
#include "pc_store.h"
#include "pc_ui_backend.h"

// START-only remote button (App side): remoteLifecycleReadyAt / remoteLifecycleStartAt below; a remote press never STOPs.
#define PC_APP_REMOTE_START_ONLY 1

namespace pc {

// 짧은 상태 변경 보호용 추상 락. 기본은 no-op (호스트 시험/단일 스레드). 펌웨어는 FreeRTOS 뮤텍스를 감싸서 전달.
class Lock {
 public:
  virtual ~Lock() {}
  virtual void lock() {}
  virtual void unlock() {}
  virtual bool tryLock() { lock(); return true; }    // 펌웨어: xSemaphoreTake(m, 0)
};

typedef uint32_t (*ClockFn)(void* ctx);             // 펌웨어: millis()

struct AppDiag {
  uint32_t stop_requests = 0;
  uint32_t high_detached = 0;
  uint32_t cur_dropped = 0;
  uint32_t refused_blocked = 0;
  uint32_t remote_ignored = 0;       // 무시된 리모컨 누름
  uint32_t remote_auth_rejected = 0; // 인증/재생 거부
  uint32_t remote_adv_dropped = 0;   // 큐 가득 참
  uint32_t remote_skipped_ticks = 0; // link_lock 이 바빠 건너뛴 횟수
  uint32_t stop_epoch = 0;
  bool settings_busy = false;
  bool io_busy = false;
};

struct ProgInfo {
  bool loaded = false, dirty = false, valid = false;
  char name[kNameMax + 1] = {0};
  uint32_t duration_ds = 0, delay_ds = 0;
  uint8_t source = 0;
};

enum class InspectResult : uint8_t { Ok, NotLoaded, EditPending, Invalid, Busy };
// Identity of one passive canonical-program copy; pub changes on every program publication.
struct ProgInspect {
  uint32_t pub = 0, epoch = 0, duration_ds = 0, delay_ds = 0;
  bool dirty = false, running = false;
  uint8_t source = 0, count = 0;
  char name[kNameMax + 1] = {0};
};

class App : public UiBackend {
 public:
  struct Config {
    bool output_enabled = false;       // 빌드/보드 프로파일 플래그
    Lock* state_lock = nullptr;        // null -> no-op
    Lock* link_lock = nullptr;         // null -> no-op
    ClockFn clock = nullptr;           // null -> 마지막 tick 시각
    void* clock_ctx = nullptr;
    ClockFn microclock = nullptr; // qualification only: uint32 monotonic microseconds
    bool pump_remote_in_tick = true;
    bool external_remote = false;   // false 이면 펌웨어가 tickRemote() 를 낮은 우선순위 태스크에서 호출
  };

  App(Actuator& act, SettingsStore& settings, ProgramStore& programs, pcr::MainLink* link, const Config& cfg);

  // ---- 펌웨어 글루 (스레드는 괄호) ----
  void begin();                                      // (setup) 설정 로드. 손상/없음 -> 기본값 + info().settings_default_used. 절대 자동 시작 안 함
  void tick(uint32_t now_ms);                        // (제어 태스크, 10 ms) tickControl + (pump_remote_in_tick ? tickRemote)
  Qualification& qualification() { return eng_.qualification(); }
  void qualificationHold(bool on) { eng_.qualificationHold(on); }
  void tickControl(uint32_t now_ms);                 // 엔진 tick + 이력 + 녹화 + 보정 결과 반영
  void tickRemote(uint32_t now_ms);                  // 리모컨 링크 tick + 이벤트 펌프 (NVS 쓰기가 일어날 수 있음)
  void onPressure(const PressureSample& s);          // (압력 센서 태스크) 동기 전달: 상태 잠금을 잡는다
  // R22F: the pressure task's hand-off. A lock-free single-producer / single-consumer ring: the producer never waits for the
  // state lock, so a control tick that holds it no longer delays the next conversion; tickControl drains the ring in order under
  // the lock before the engine tick. A full ring keeps only the newest sample beyond it (lock-free triple buffer, delivered in
  // sequence order); the samples in between are lost, counted here and seen by the engine as the sequence gap.
  void postPressure(const PressureSample& s);
  bool tryGetSettings(Settings* out);               // R22F: non-blocking settings copy (false while the state lock is held)
  uint32_t pressureDrops() const { return pq_drop_.load(); }
  void onCurrent(const CurrentSample& s);            // (전류 센서 태스크)
  void onRemoteAdv(const uint8_t* mac6, int8_t rssi, const uint8_t* payload, size_t len, uint32_t now_ms);  // (BLE 호스트 태스크: 큐에만 넣음)
  bool nextRemoteAdv(pcr::AdvOut& a, uint32_t now_ms);   // (BLE/광고 태스크)
  bool remoteAdvActive(uint32_t now_ms);
  bool remoteWantScan();
  void setSdPresent(bool present);
  void setInfo(const InfoStatus& info);              // fw_version/board/panel/free_heap 등. uptime/output/default 플래그는 App 이 채움

  // ---- 스레드 안전 읽기 (콘솔 등 UI 태스크가 아닌 곳용) ----
  void getSnapshot(Snapshot* out);
  void getSettings(Settings* out);
  void getRemote(RemoteStatus* out);
  void getCal(CalStatus* out);
  void getInfo(InfoStatus* out);
  // Main121: where the active esc_us / esc_ms came from: "sidecar", or the reason of the legacy fallback (1000 us / 500 ms)
  const char* escSource() const { return defaults_used_ ? escSidecarStateStr(kEsDefaults) : escSidecarStateStr(settings_store_.escState()); }
  void getDiag(AppDiag* out);
  void getTuneDiag(TuneDiag* out);   // R7 read-only latched autotune evidence (locked copy)
  Engine::AlignLadderDiag alignLadderDiag();   // R12 read-only cold Align ladder record (locked copy)
  void getTraceInfo(TuneTraceInfo* out);                                                    // R10 trace summaries (one bounded locked copy)
  void getTracePage(int dir, bool bind, uint32_t run, uint32_t off, TuneTracePage* out);    // R10 one page of one direction record (locked copy of <=16 rows)
  void getVgPage(VgPage* out, int page = -1);                                                  // R22B locked copy of the run's variogram summary (R22C: + one long-point page)
  void getRatePage(int page, RatePage* out);                                                 // R22 one page of rate-stage rows (locked copy of <=6 rows)
  // Main115 MG90 follow-up: the Manual direct operation's current trace (pc_current_trace.h). Read-only bounded locked copies: the
  // header, or the header + one page of <= 16 rows. No arm, STOP, epoch change, clear or output; formatting runs without the lock.
  void getCurrentTraceInfo(CurrentTraceInfo* out);
  void getCurrentTracePage(uint16_t page, CurrentTracePage* out);
  void getCurrentNoise(CurrentNoiseInfo* out);   // Main115 LPF delta: live magnitude filter + idle spike log (bounded locked copy, read-only)
  bool attachTraceStorage(TuneTrace* mem);                                                  // R10B (setup, before the tasks start) bind owner-provided trace storage once; false = refused, autotune stays refused
  bool programInfo(ProgInfo* out);
  InspectResult inspectProgram(uint8_t* pkt, size_t cap, ProgInspect* out);   // R11A passive: one coherent PCPv2 copy under the state lock, no state change
  uint32_t stopEpoch() const { return eng_.stopEpoch(); }          // 정지/완료/오류가 엔진에 반영될 때마다 증가
  uint32_t inputEpoch() const override { return eng_.inputEpoch(); }
  StartResult startManualAt(float t, uint32_t epoch) override;
  StartResult startProgramAt(uint32_t epoch) override;
  StartResult jogAt(Dir d, uint16_t ms, uint32_t epoch) override;
  StartResult goalAt(Dir d, float target_mmh2o, uint32_t drive_budget_ms, uint32_t epoch);   // R12 pressure-goal approach (console)
  void getGoal(GoalStatus* out);
  // Main113 Manual direct valve controls (Engine::startDirect). A fresh request (epoch == inputEpoch, no STOP pending) whose engine
  // gates pass EXPLICITLY replaces an active Run/Jog (StopReason::Replaced) and any waiting request (kPrReplaced); nothing replaced is
  // ever resumed. A refused request changes nothing and never waits (no delayed start). *cmd_epoch = the epoch the operation runs in.
  StartResult valveTravelAt(Dir d, uint32_t epoch, uint32_t* cmd_epoch) override;
  StartResult valveHoldAt(Dir d, uint32_t epoch, uint32_t* id, uint32_t* cmd_epoch) override;
  bool valveHoldRenewAt(uint32_t id, uint32_t epoch) override;
  void valveHoldEnd(uint32_t id, bool lost) override;
  // Main115: the direct operations' startup / end-stop policy (Engine::setStartPolicy, pc_current.h). Nothing in the firmware calls the
  // setter: the unqualified all-zero policy is used until measured values exist.
  bool setStartPolicy(const StartPolicy& p);
  StartPolicy startPolicy();
  // R22E: locked copies of the last one-shot valve drive and of the latest servo output evidence (register / on-chip pad input)
  bool jogStatus(JogStatus* out) override;
  bool outputEvidence(OutputObs* out) override;                                                          // R12 locked copy of the goal run record
  uint32_t stopRequests() const { return eng_.stopRequests(); }    // stop() 호출 즉시 증가 (모든 경로)
  bool controlActive() const { return eng_.outputActive(); }       // Run/Jog/Cal (락 없음, 모든 스레드)
  const char* lastRefusal() const { return eng_.lastRefusal(); }
  SetResult resetSettingsEx();                       // resetSettings() 와 같되 결과를 돌려줌
  bool remoteArmed() const { return armed_.load(); }
  SettingsSaveResult settingsSaveResult() { Guard g(sl_);return settings_result_; }

  // ---- UiBackend ----
  uint32_t nowMs() override;
  bool prepareTuneRecordAt(uint32_t epoch,uint32_t pending_id=0);
  bool nativeOutput(int* us,uint8_t* kind){return act_.normalSelected(us,kind);}
  uint32_t nativeStamp(){return act_.nativeStamp();}
  bool tripSelectionLive(uint32_t epoch,int8_t dir,uint16_t us){return act_.tripSelectionLive(epoch,dir,us);}
  uint32_t trackingTripCapture(uint32_t epoch,int8_t dir,uint16_t us){return act_.trackingTripCapture(epoch,dir,us);}
  bool nativeAcquisition(int8_t* dir,uint8_t* kind){return act_.nativeAcquisition(dir,kind);}
  bool nativeAcquisition(int8_t* dir,uint8_t* kind,uint16_t* us){return act_.nativeAcquisition(dir,kind,us);}   // Main115 MG90 follow-up
  const Snapshot& snapshot() override;               // UI 태스크 전용 사본
  const Settings& settings() override;
  int historyCount() override;
  void historyAt(int i, float* pressure, float* target, bool* valid) override;
  bool historySampleAt(int i, float* pressure, float* target, bool* valid, uint32_t* ms) override;
  const InfoStatus& info() override;
  const RemoteStatus& remote() override;
  const CalStatus& cal() override;
  const ProgramData* program() override; // UI-task-only snapshot, not an alias of mutable work_
  bool programDirty() override;
  const char* faultText(Fault f) override;

  void stop(StopReason why) override;
  bool maintenanceEnter();
  bool maintenanceEnterAt(uint32_t epoch);
  void maintenanceExit();
  // Exclusive stopped/detached reservation; no state mutex held during flash.
  bool storageEnter(uint32_t epoch);
  void storageExit();
  class StorageReservation {
    App& app_; bool held_;
    StorageReservation(const StorageReservation&) = delete;
    StorageReservation& operator=(const StorageReservation&) = delete;
   public:
    StorageReservation(App& app, uint32_t epoch):app_(app),held_(app.storageEnter(epoch)){}
    ~StorageReservation(){if(held_)app_.storageExit();}
    explicit operator bool() const { return held_; }
  };
  bool maintenanceActive() const { return maintenance_on_.load(); }
  // generation=0 projects durable identity only; it must NEVER complete/cancel a UI window.
  bool externalPaired(bool paired, uint32_t window_generation = 0);
  void pairCancelAt(uint32_t window_generation);
  // Registration PREPARING (external remote): the generation of the accepted preparation, or 0; and the native owner's
  // readiness after the complete check of the cached images, which opens the real 60 s consent window at that moment.
  uint32_t pairPreparation();
  bool pairReadyAt(uint32_t window_generation);
  bool externalPress(uint32_t epoch, bool persisted);
  bool externalPressAt(uint32_t epoch, bool persisted, uint32_t serial);   // R22J142: serial = the lifecycle serial at reception
  // START-only remote button, native receiver (r3::NowMain via the radio owner): a fresh qualified press of the current Program
  // lifecycle while that run owns the output (aligned / re-prepared / natural-end hold). Ready = it would start now; Start = do it
  // (aligned / re-prepared: its clock once; natural-end hold: the same program again from t = 0). The receiver holds that counter in
  // RAM (no flash while the run owns the output); everything else about the press is rechecked here under the App lock.
  bool remoteLifecycleReadyAt(uint32_t epoch, uint32_t serial);
  bool remoteLifecycleStartAt(uint32_t epoch, uint32_t serial);
  bool renderEnter() override;
  void renderExit() override;
  bool externalUnpairRequested() { return external_unpair_.exchange(false); }                // 락 없음
  // ---- R322 "연결" (I0 pc_conn.h, writer R): the App is the policy gate in front of the native owner's ConnPort ----
  void setConnPort(ConnPort* port) { conn_port_.store(port); }   // (setup) the native radio owner; null = NoPort
  ConnResult connRequest(ConnCmd cmd, const char* text, size_t len) override;
  void connView(ConnView* out) override;
  bool admitPairCommit(uint32_t window);
  bool finishPairCommit(uint32_t window, bool committed);
  uint32_t otaAdmissionStops() const { return ota_admission_stops_.load(); }
  bool otaHoldActive() const { return ota_hold_.load(); }
  void otaHoldExit();                                            // (radio task) the pull session ended without a reboot
  bool otaScratchRelease(uint32_t epoch); // after stopped/output hold, before STA/TLS
  bool otaScratchRestore();              // after TLS/STA cleanup, BEFORE receiver restoration
  bool recorderStorageReady() { Guard g(sl_); return rec_.storageReady(); }
  // BASE-CACHED REMOTE OTA (radio task). remoteFwEnter: the pairing-time remote-firmware transfer takes the SAME
  // motor-safe hold as OtaCheck (Stopped, no servo/pending/maintenance/recovery, inhibit first); released by
  // otaHoldExit(). ioEnter/ioExit: one SD operation of the remote-image cache, exclusive with program-file I/O.
  bool remoteFwEnter(uint32_t epoch);
  bool ioEnter();
  void ioExit();
  bool ackFault() override;

  StartResult startManual(float target_mmh2o) override;
  SetResult setTarget(float target_mmh2o) override;
  StartResult jog(Dir d, uint16_t ms) override;

  int listPrograms(const char* dir, int offset, ProgramEntry* out, int max, int* total) override;
  FileResult loadProgram(const char* path) override;
  FileResult saveProgram(const char* path, bool overwrite) override;
  FileResult deleteProgram(const char* path) override;
  ProgramData* editProgram() override;
  uint32_t programPublication() override;   // R22J176: see UiBackend
  const ProgramData* programViewAt(uint32_t* token) override;
  ProgramData* editProgramChecked(uint32_t expected) override;
  void markEdited() override;
  bool rebuildProgram() override;
  void discardProgram() override;
  StartResult startProgram() override;
  void setRemoteArmed(bool armed) override;

  StartResult startRecord() override;
  bool stopRecord() override;
  const char* lastRecordMsg() const { return rec_msg_; }

  SetResult applySettings(const Settings& s) override;
  StartResult startCal(CalKind k) override;
  StartResult startCalAt(CalKind k, uint32_t epoch) override;
  void cancelCal() override;
  void resetSettings() override;
  SetResult resetSettingsChecked() override { return resetSettingsEx(); }
  TuneStatus tune() override;   // R22B: by-value copy under the state lock (no shared copy, no pointer into the Engine)
  StartResult startAutotuneAt(float target,uint32_t epoch) override;
  SetResult applyAutotuneAt(uint32_t epoch) override;
  // R322: the model-metadata sidecar of mode (CtlMode value) as last read/bound (no I/O here). true only when status == Valid.
  bool modelMeta(uint8_t mode, ModelMeta322* out, MetaStatus322* status) override;
  uint8_t modelMetaVersion() const;   // actual sidecar record version read (0: none / unreadable)
  bool touchRecoveryEnter() override;
  void touchRecoveryExit() override;
  FileResult createFolder(const char*,const char*) override;
  FileResult newProgramName(const char*,const char*) override;
  void programView(bool on) override;
  void remoteView(bool on, float shown_target) override;
  StartResult alignProgramAt(uint32_t epoch) override;
  bool ackProgramDoneAt(uint32_t epoch, uint32_t serial) override;
  bool clearExecutionAt(uint32_t epoch) override;
  uint32_t runGeneration() override;
  bool runTraceAt(int col,float* pressure) override;

  bool pairOpen() override;
  void pairConfirm(bool accept) override;
  void pairCancel() override;
  bool unpair() override;

 private:
  friend class Console;
  StartResult valveEndpoint400OnceAt(Dir d, uint32_t epoch);
  void tickControlCore(uint32_t now);
  void tickControlContinuation();
  bool pendingStorageContext(uint32_t& epoch, uint32_t& id);
  struct Guard {
    Lock* l;
    explicit Guard(Lock* x) : l(x) { l->lock(); }
    ~Guard() { l->unlock(); }
  };
  bool pairOpenAt(uint32_t* window_generation);
  bool pairPrepareAt(uint32_t* window_generation);
  struct AdvIn { uint8_t mac[6]; int8_t rssi; uint8_t len; uint8_t data[62]; uint32_t epoch; uint32_t serial; };   // R22J142: serial at reception
  static const int kAdvQ = 8;

  bool progRunActive_locked() const { return eng_.state() == RunState::Run && eng_.source() == RunSource::Program; }
  void fillSnapshot_locked(Snapshot* o, uint32_t now);
  StartResult startProgram_locked(uint32_t now, uint32_t epoch);
  // R22J accepted-request slot (docs/R22J-COMMAND-EXECUTION.md 3): one request (manual 1 / program 2 / tune 3) the Engine could
  // not start yet for a WAITABLE reason; a newer accepted request replaces it; any STOP request revokes it (never an automatic
  // start after STOP); a refusal reason (STOP / fault / output / button / settings / storage) ends it with that reason.
  // step: 0 start when possible, 3 explicit Tune record preparation off-lock.
  // R22J142 kind 4: the alignment of an explicit GUI program open (never a clock start); never starts identification.
  struct Pend { uint8_t kind = 0, why = 0, step = 0; float target = 0; uint32_t stops = 0, id = 0; };
  uint32_t pend_serial_ = 0;
  bool pendingRecordMatches(uint32_t id) const { return id&&pend_.id==id&&pend_.step==3&&pend_.stops==eng_.stopRequests()&&!eng_.stopPending(); }
  Pend pend_; uint8_t pend_last_ = 0, app_why_ = 0;   // app_why_: an App-level wait reason of the latest attempt (Engine::kSw*)
  void invalidateTuneReview_locked();
  StartResult admit_locked(uint8_t kind, float target, uint32_t epoch, uint32_t now);
  StartResult valveStart_locked(uint8_t kind, Dir d, uint32_t epoch, uint32_t now, uint32_t* id, uint32_t* cmd_epoch);   // Main113
  StartResult tryStart_locked(uint8_t kind, float target, uint32_t epoch, uint32_t now, bool first);
  bool waitOn_locked(StartResult r, uint32_t epoch, uint32_t now);   // keeps pend_ waiting on the engine's reason; false = refusal
  void pendTick_locked(uint32_t now);
  SetResult applyAutotuneResultAt(uint32_t epoch,uint32_t run);
  // R322: bind mode's sidecar entry to the just-saved core ns (outside sl_, settings_busy_ held). run: this run's metadata (nullptr:
  // carry the prior entry); keep_prior_meas: the saved tuple is the earlier measured one (retained) -- its measurement bits stay.
  void meta322Bind_io(const Settings& prior,const Settings& ns,uint8_t mode,const ModelMeta322* run,uint8_t manual_add,bool keep_prior_meas);
  void meta322Refresh_io(const Settings& core);   // read both entries (no write) into the cache
  ModelMeta322 meta322_[2];
  MetaStatus322 meta322_st_[2] = {MetaStatus322::Unknown, MetaStatus322::Unknown};
  uint8_t meta322_ver_ = 0;
  uint32_t meta322_gen_ = 0;
  void meta322Carry_io(const Settings& prior,const Settings& ns,uint8_t skip_mode=255);
  void resetWork_locked();
  bool ensureValid_locked();
  void applyRemoteEvent(const pcr::Event& e, uint32_t now, uint32_t epoch, uint32_t serial, bool serial_known);
  bool ackDone_locked(uint32_t now, uint32_t epoch);   // R22J142: the natural-end hold's acknowledgement (GUI 확인)
  // START-only remote: the lifecycle press predicate (without the counter-persistence flag, which each caller supplies) and its Start
  bool lifecyclePress_locked(uint32_t epoch, uint32_t serial, bool serial_known) const;
  bool lifecycleStart_locked(uint32_t now, uint32_t epoch);
  bool remoteManualStart_locked(uint32_t epoch, bool persisted, uint32_t now);
  void persistCal(const Settings& ns, bool* persisted);
  bool recNameFree(const char* dir, char* out_name, size_t cap);

  Actuator& act_;
  SettingsStore& settings_store_;
  ProgramStore& programs_;
  pcr::MainLink* link_;
  Config cfg_;
  Lock nolock_;
  Lock* sl_;
  Lock* ll_;

  Engine eng_;
  History hist_;
  Recorder rec_;

  Settings set_;
  std::atomic<bool> maintenance_on_{false};
  std::atomic<bool> external_unpair_{false};
  std::atomic<ConnPort*> conn_port_{nullptr};
  std::atomic<uint32_t> ota_admission_stops_{0};
  std::atomic<bool> ota_hold_{false};          // R322: an accepted OTA pull session owns the output inhibit
  uint32_t conn_seq_ = 0, conn_port_seq_ = 0, conn_sig_ = 0; bool conn_init_ = false;   // R322: App-side ConnView change counter
  uint32_t external_pair_stops_=0, external_pair_commit_=0;
  uint32_t external_pair_until_ = 0;
  bool defaults_used_;
  bool settings_busy_;
  SettingsSaveResult settings_result_;
  bool settings_unknown_ = false, settings_projection_pending_ = false;
  void publishSettings_locked(const Settings& accepted) {
    set_=accepted;defaults_used_=false;
    // A foreign active operation owns its live controller/PID context.
    settings_projection_pending_=!eng_.setSettings(accepted);
  }
  bool cal_persist_failed_, cal_reject_;
  uint32_t seen_epoch_;
  std::atomic<uint32_t> last_tick_;
  static const uint8_t kPostCap = 16;                 // R22F: ~0.8 s of samples at 19 Hz
  PressureSample pq_[kPostCap];
  std::atomic<uint32_t> pq_head_{0}, pq_tail_{0}, pq_drop_{0};
  PressureSample pl_[3];                              // R22F: newest sample beyond a full ring (triple buffer)
  std::atomic<uint8_t> pl_mid_{1};                    // published slot | 4 while it holds an unread sample
  uint8_t pl_w_ = 0, pl_r_ = 2;                       // producer's / consumer's own slot
  uint32_t pq_last_seq_ = 0, pq_seen_drop_ = 0; bool pq_have_last_ = false;   // consumer: last delivered sequence (never deliver an older one)
  void deliverPosted(const PressureSample& s);
  std::atomic<bool> armed_;

  ProgramData work_;
  ProgramData edit_work_; // single outstanding writer, never read by control/console
  ProgramData ui_program_; // UI-task-only immutable snapshot until next program()
  ProgramData io_;
  bool loaded_, dirty_, io_busy_, rebuild_failed_;
  bool edit_writer_ = false; // editProgram -> markEdited/rebuild: one live writer
  bool edit_pending_ = false;  // mutable access closes admission until explicit commit
  uint32_t edit_ctr_;
  uint32_t prog_pub_ = 1;   // R22J176: program publication token (nonzero); edit_ctr_ keeps its dirty/inspect meaning
  void publishProgram_locked() { if (++prog_pub_ == 0) prog_pub_ = 1; }
  char cur_dir_[kNameMax + 1];
  const char* rec_msg_;

  InfoStatus info_;
  bool sd_present_;
  RemoteStatus rstat_;
  uint32_t remote_ignored_, remote_auth_rej_, remote_adv_dropped_, remote_skipped_;
  AdvIn advq_[kAdvQ];
  uint8_t aq_h_, aq_n_;

  // UI 태스크 전용 사본 (snapshot()/settings()/... 가 반환하는 참조)
  Snapshot ui_snap_;
  Settings ui_set_;
  InfoStatus ui_info_;
  RemoteStatus ui_remote_;
  CalStatus ui_cal_;
  bool recovery_on_=false;
  std::atomic<bool> view_open_{false},view_permit_{false};
  std::atomic<bool> manual_view_{false};   // Core remote: the Manual screen is open (UI remoteView hook)
  float manual_view_target_ = NAN;          // ... and the target it shows (under sl_)
  uint32_t run_generation_=0;
  float run_trace_[304]={};bool run_trace_valid_[304]={};bool run_trace_done_=false;
};

}  // namespace pc
