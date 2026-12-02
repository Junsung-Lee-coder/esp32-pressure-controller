// pc_recorder.h -- RAM 압력 녹화기: 100 ms 주기, 최대 6000점(600 s), 무효 샘플은 NaN.
// 정지 -> pc::reduceRecording -> 최대24 제어점/오차5 이내 또는 거부. 가짜 데이터 금지: 유효 샘플이 부족하면 실패한다.
// Full 6000-float backing in two equal owned blocks, checked at construction.
// No 24000-byte contiguous allocation is required. Only semantically empty Idle
// scratch may be lent to TLS. Recording/Full data is never lent or discarded.
#pragma once
#include "pc_types.h"

namespace pc {

class Recorder {
 public:
  static const int kMax = 6000;                  // 600 s
  static const int kBlockSamples = kMax / 2;
  static const uint32_t kPeriodMs = 100;
  static const int kMinValid = 10;               // 1 s 분량 미만이면 실패
  enum class State : uint8_t { Idle = 0, Recording = 1, Full = 2 };   // Full = 최대 도달로 자동 정지, 데이터 보관 중

  struct Result {
    bool ok = false;
    int n = 0, n_valid = 0, clamped = 0;
    float max_error_mmh2o = 0;
    uint32_t duration_ds = 0;
    const char* msg = "";                        // 정적 한국어 문구
  };

  Recorder();
  ~Recorder();
  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;
  static constexpr size_t scratchBytes() { return sizeof(float) * kMax; }
  bool storageReady() const { return p_[0] != nullptr && p_[1] != nullptr && !lent_; }
  bool storageLent() const { return lent_; }
  bool lendIdleStorage();
  bool restoreStorage();
  void cancel() { state_ = State::Idle; n_ = 0; start_ms_ = 0; }
  bool start(uint32_t now_ms);                   // 이미 활성이면 false
  // 제어 tick마다. valid=false 이면 해당 슬롯은 NaN. 지연으로 건너뛴 슬롯도 NaN 으로 채운다(균일 시간축 유지).
  void tick(uint32_t now_ms, bool valid, float mmh2o);
  State state() const { return state_; }
  bool active() const { return state_ != State::Idle; }
  int count() const { return n_; }
  uint32_t elapsedDs() const { return n_ > 0 ? (uint32_t)(n_ - 1) : 0u; }   // 첫~마지막 샘플 간격 (0.1 s 단위) = 프로그램 duration 과 동일 정의
  static uint32_t maxDs() { return (uint32_t)(kMax - 1); }
  // 정지하고 최대24점으로 정리. 성공 시 out/duration_ds 채움. 항상 Idle 로 돌아간다(실패 포함: 데이터 폐기).
  Result finish(float target_max_mmh2o, ProgramData& out);
  float sampleAt(int i) const { return (i >= 0 && i < n_) ? sample(i) : 0.0f; }

 private:
  State state_;
  int n_;
  uint32_t start_ms_;
  float& sample(int i) { return p_[i / kBlockSamples][i % kBlockSamples]; }
  const float& sample(int i) const { return p_[i / kBlockSamples][i % kBlockSamples]; }
  float* p_[2] = {nullptr, nullptr};
  bool lent_ = false;
};

}  // namespace pc
