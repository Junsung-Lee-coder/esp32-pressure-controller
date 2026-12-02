// pc_console.h -- 줄 단위 진단 콘솔 (UART/USB 시리얼). 한 줄에 JSON 객체 하나로 응답. 힙 없음, 블로킹 없음.
//
// 안전:
//   * 바이트 0x03(Ctrl-C) 또는 '!' 는 줄 어디서든(줄 중간/너무 긴 줄 안에서도) 즉시 App::stop(Console) 을 호출하고
//     {"ok":true,"stop":true} 로 응답한다. 현재 입력 중이던 줄은 폐기된다 ("jog open 500!" 가 stop 직후 실행되지 않도록).
//   * 구동 명령(jog, start manual, prog start, 실행 중 target, remote arm on)은 먼저 'arm <5..120>' 이 필요하다.
//     arm 창은 자동 만료되고 어떤 stop(어느 경로든)으로도 취소된다.
//   * 줄 최대 160자. 넘치면 줄 끝에서 오류 응답 후 다음 줄부터 재동기화.
// 스레드: onByte/tick 은 같은 태스크(시리얼 태스크)에서. 싱크(write)는 비블로킹이어야 한다(가득 차면 버릴 것).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "pc_app.h"

namespace pc {

// R7: pure serializer of one latched autotune section into a caller buffer; false when the buffer is too small. No locks, no I/O.
bool tuneDiagJson(const TuneDiag& d, const char* sec, char* out, size_t cap);

// R10: pure serializers of the early-response trace replies (one line each, no newline); false when the buffer is too small. No locks, no I/O.
bool tuneTraceInfoJson(const TuneTraceInfo& ti, char* out, size_t cap);
bool tuneTracePageJson(const TuneTracePage& tp, char* out, size_t cap);
// Main115 MG90 follow-up: pure serializers of the Manual direct operation's current-trace replies (`ctrace`, `ctrace <page>`). No locks, no I/O.
bool currentTraceInfoJson(const CurrentTraceInfo& ci, char* out, size_t cap);
bool currentTracePageJson(const CurrentTracePage& cp, char* out, size_t cap);
bool currentNoiseJson(const CurrentNoiseInfo& ni, char* out, size_t cap);   // Main115 LPF delta: `ctrace spikes`
bool ratePageJson(const TuneDiag& d, const RatePage& p, int page, char* out, size_t cap);

class ConsoleHooks {
 public:
  virtual ~ConsoleHooks() {}
  virtual bool r3Command(int, char**, char*, size_t) { return false; }
  virtual bool r3CommandAt(int n,char** a,char* out,size_t cap,uint32_t) { return r3Command(n,a,out,cap); }
  // I2C 버스 스캔. 미지원이면 false. 성공 시 found[0..*n) 에 7비트 주소.
  virtual bool i2cScan(uint8_t* found, int max, int* n) { (void)found; (void)max; if (n) *n = 0; return false; }
  virtual bool touch(int x, int y) { (void)x; (void)y; return false; }
  virtual bool touchAt(int x, int y, uint32_t epoch) { (void)epoch; return touch(x, y); }
  // True means one bounded GUI gesture was queued, NOT that a GUI action/start occurred.
  virtual bool touchHoldAt(int x, int y, uint32_t ms, uint32_t epoch) { (void)x; (void)y; (void)ms; (void)epoch; return false; }
  // Synchronous revocation barrier before an explicit arm-off success reply.
  // Targets without synthetic input retain their previous no-op behavior.
  virtual void touchDisarm() {}
  // 시스템 정보 JSON 조각(중괄호 없이, 예: "\"heap\":123,\"reset\":\"poweron\""). 미지원이면 false.
  virtual bool sys(char* out, size_t cap) { (void)out; (void)cap; return false; }
  virtual bool qualification(const char*,char*,size_t) { return false; }
  // v0.1.50 SD diagnostic log: `sdlog [status|on|off]`. Full JSON reply in out. No arm, no motion, no network. false = unavailable.
  virtual bool sdlog(int, char**, uint32_t /*line_epoch*/, uint32_t /*now*/, char*, size_t) { return false; }
};

class Console {
 public:
  static const size_t kLineMax = 192; // bounded public token + maximum 63-byte ASCII credential
  static const uint32_t kStreamMinMs = 100;
  static const uint32_t kStreamDefaultMs = 500;

  Console(App& app, ConsoleHooks* hooks = nullptr);
  void onByte(uint8_t c, uint32_t now_ms);
  void tick(uint32_t now_ms);
  void setSink(void (*write)(const char*, void*), void* ctx) { sink_ = write; sink_ctx_ = ctx; }

  // 시험/진단
  bool armed(uint32_t now_ms) { return armedNow(now_ms); }
  uint32_t stopsHandled() const { return stops_; }

 private:
  void execute(uint32_t now);
  void doStop();
  bool armedNow(uint32_t now);
  bool needArm(uint32_t now);                     // 아니면 오류 응답까지 하고 false
  void send(const char* s);                       // 한 줄(개행 포함)로 싱크에 전달
  void err(const char* msg);
  void okSimple();
  void startResultReply(StartResult r);
  void cmdStatus(uint32_t now);
  void cmdTuneDiag(int argc, char** argv);        // R7: read-only latched autotune evidence, no arm, no stream
  void sendVg(int page);                          // R22B: 'tunediag vg' (variogram summary, own locked copy); R22C: page >= 0 'vgl<page>'
  void cmdTuneTrace(int argc, char** argv);       // R10: read-only paged early-response trace, no arm, no stream
  void cmdCurrentTrace(int argc, char** argv);    // Main115 MG90 follow-up: read-only paged current trace, no arm, no stream
  void cmdSettings();
  void cmdSet(int argc, char** argv);
  void cmdProg(int argc, char** argv, uint32_t now);
  void cmdPair(int argc, char** argv);
  void emitStream(uint32_t now);

  App& app_;
  ConsoleHooks* hooks_;
  void (*sink_)(const char*, void*);
  void* sink_ctx_;

  char line_[kLineMax + 1];
  uint32_t line_epoch_ = 0;
  size_t n_;
  bool overflow_, discard_;

  bool armed_;
  uint32_t armed_until_, arm_reqs_, arm_epoch_;
  bool stream_on_;
  uint32_t stream_ms_, stream_next_;
  uint32_t stops_;
  char out_[1536];
  TuneDiag td_;                                   // locked copy target (kept off the serial task stack)
  TuneTracePage tp_;                              // R10 locked copy target for one trace page (off the serial task stack)
  RatePage rp_;                                   // R22 locked copy target for one page of rate-stage rows (off the serial task stack)
  TuneTraceInfo ti_;
  CurrentTracePage ctp_;                          // Main115 MG90 follow-up: locked copy target for the current-trace header / one page
  CurrentNoiseInfo cni_;                          // Main115 LPF delta: locked copy target for `ctrace spikes`
  char frag_[512];                                // sys 훅 출력 조각 (스택 절약)
};

}  // namespace pc
