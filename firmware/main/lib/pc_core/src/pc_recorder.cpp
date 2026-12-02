#include "pc_recorder.h"
#include "pc_profile.h"
#include <math.h>
#include <stdlib.h>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_heap_caps.h>
#endif
namespace pc {
static float* recordingBlockAlloc() {
  static_assert(Recorder::kBlockSamples * 2 == Recorder::kMax, "equal full-capacity blocks");
#ifdef ARDUINO_ARCH_ESP32
  return static_cast<float*>(heap_caps_malloc(sizeof(float) * Recorder::kBlockSamples, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#else
  return static_cast<float*>(malloc(sizeof(float) * Recorder::kBlockSamples));
#endif
}
static void recordingFree(float* p) {
#ifdef ARDUINO_ARCH_ESP32
  heap_caps_free(p);
#else
  free(p);
#endif
}
Recorder::Recorder() {
  cancel();
#if !PC_CORE_MINIMAL
  restoreStorage();
#endif
}
Recorder::~Recorder() { recordingFree(p_[0]); recordingFree(p_[1]); }
bool Recorder::lendIdleStorage() {
  if (state_ != State::Idle || n_ != 0 || !storageReady()) return false;
  recordingFree(p_[0]); recordingFree(p_[1]);
  p_[0] = p_[1] = nullptr; lent_ = true; return true;
}
bool Recorder::restoreStorage() {
#if PC_CORE_MINIMAL
  return false;
#else
  // The radio owner's lease ends even if this optional EMPTY buffer is unavailable.
  // Never alter a Recording/Full payload, or shrink the 6000-point capacity.
  if (state_ != State::Idle || n_ != 0) return storageReady();
  lent_ = false;
  if (p_[0] && p_[1]) return true;
  // One finite, all-or-nothing acquisition, only for semantically empty Idle.
  // Do not retain half capacity after refusal; the next explicit start may retry.
  float* first = recordingBlockAlloc();
  float* second = first ? recordingBlockAlloc() : nullptr;
  if (!second) { recordingFree(first); return false; }
  p_[0] = first; p_[1] = second;
  return true;
#endif
}
static bool fin(float v) { return isfinite(v); }
bool Recorder::start(uint32_t now) {
#if PC_CORE_MINIMAL
  (void)now; return false;
#else
  if (state_ != State::Idle || lent_) return false;
  // One two-block acquisition per explicit permitted start, never an auto/tick retry.
  if (!storageReady() && !restoreStorage()) return false;
  state_ = State::Recording; n_ = 0; start_ms_ = now; return true;
#endif
}
void Recorder::tick(uint32_t now, bool valid, float value) {
  if (state_ != State::Recording) return;
  const int32_t el = (int32_t)(now-start_ms_);
  if (el < 0) return;
  const uint32_t slot = (uint32_t)el/kPeriodMs;
  while ((uint32_t)n_ <= slot && n_ < kMax) {
    sample(n_) = (uint32_t)n_ == slot && valid && fin(value) ? value : NAN;
    ++n_;
  }
  if (n_ >= kMax) state_ = State::Full;
}
Recorder::Result Recorder::finish(float max, ProgramData& out) {
  Result r; r.n = n_; state_ = State::Idle; n_ = 0;
  for (int i = 0; i < r.n; ++i) if (fin(sample(i))) {
    ++r.n_valid; if (sample(i) < 0 || sample(i) > max) ++r.clamped;
  }
  if (r.n < 2 || r.n_valid < kMinValid) { r.msg = "유효 샘플 10개 이상 필요"; return r; }
  if (r.n_valid*2 < r.n) { r.msg = "유효 샘플 비율 50% 미만"; return r; }
  if (!fin(max) || max <= 0 || r.clamped) { r.msg = "녹화 압력 범위 밖: 저장 거부"; return r; }
  if (!reduceRecording(p_[0],p_[1],kBlockSamples,r.n,out,&r.max_error_mmh2o)) {
    r.msg = "24점/오차 5 mmH2O 이내 표현 불가: 저장 거부"; return r;
  }
  r.duration_ds = (uint32_t)r.n-1; r.ok = true; r.msg = "녹화 완료 (24점 이하, 오차 5 이내)"; return r;
}
} // namespace pc
