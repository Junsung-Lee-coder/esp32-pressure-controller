// pc_history.h -- 그래프 이력 링: 240점 x 250 ms (압력, 목표, 유효). RAM 전용, 힙 없음.
#pragma once
#include "pc_types.h"

namespace pc {

class History {
 public:
  History() { clear(); }
  void clear() { head_ = 0; n_ = 0; have_due_ = false; due_ = 0; }
  // 제어 tick마다 호출. 250 ms 주기 경계에서만 한 점을 쌓는다. 멈췄다 돌아오면(>= 4 주기) 주기를 재동기화한다.
  void tick(uint32_t now_ms, float pressure, float target, bool valid) {
    if (!have_due_) { have_due_ = true; due_ = now_ms; }
    int32_t late = (int32_t)(now_ms - due_);
    if (late < 0) return;
    push(pressure, target, valid, now_ms);
    due_ += kHistoryPeriodMs;
    if ((int32_t)(now_ms - due_) >= (int32_t)(3 * kHistoryPeriodMs)) due_ = now_ms + kHistoryPeriodMs;
  }
  void push(float pressure, float target, bool valid, uint32_t now_ms = 0) {
    p_[head_] = pressure; t_[head_] = target; v_[head_] = valid ? 1 : 0;
    ms_[head_] = now_ms;
    head_ = (head_ + 1) % kHistory;
    if (n_ < kHistory) n_++;
  }
  int count() const { return n_; }
  bool timeAt(int i, uint32_t* ms) const {
    if(!ms || i<0 || i>=n_)return false;
    *ms=ms_[(head_-n_+i+2*kHistory)%kHistory];return true;
  }
  // i = 0 가장 오래됨 .. count()-1 가장 최신.
  bool at(int i, float* pressure, float* target, bool* valid) const {
    if (i < 0 || i >= n_) return false;
    int idx = (head_ - n_ + i + 2 * kHistory) % kHistory;
    if (pressure) *pressure = p_[idx];
    if (target) *target = t_[idx];
    if (valid) *valid = v_[idx] != 0;
    return true;
  }

 private:
  float p_[kHistory];
  float t_[kHistory];
  uint32_t ms_[kHistory]; // actual acquisition tick, never inferred from array position
  uint8_t v_[kHistory];
  int head_, n_;
  bool have_due_;
  uint32_t due_;
};

}  // namespace pc
