#pragma once
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if configUSE_PREEMPTION != 1 || configUSE_TIME_SLICING != 1 || configUSE_MUTEXES != 1 || INCLUDE_vTaskPrioritySet != 1
#error OTA cooperation requires the qualified preemptive time-sliced priority API configuration
#endif

namespace pcota {
// main.cpp creates this one task at base2/core0. This is an owned scheduling
// policy, NOT a snapshot of inherited/effective priority. No other application
// priority writer targets this task. No trace-only API or SDK configuration change.
constexpr UBaseType_t kRadioWorkBasePriority=2;
inline std::atomic<TaskHandle_t>& radioWorkTask() {
  static std::atomic<TaskHandle_t> owner{nullptr};
  return owner;
}
inline void bindRadioWorkTask() {
  TaskHandle_t expected=nullptr;
  radioWorkTask().compare_exchange_strong(expected,xTaskGetCurrentTaskHandle());
}
inline unsigned& radioWorkDepth() {
  // Accessed only by the bound radio task after the current-task check.
  static unsigned depth=0;
  return depth;
}

// The existing tick time-slices the work with IDLE0 while its base is idle0.
// IDF4.4.7 vTaskPrioritySet updates base but preserves a currently inherited
// effective priority. Never save/restore an inherited priority as normal policy.
class ScopedOtaWork {
  TaskHandle_t self_=nullptr;
  bool active_=false;
 public:
  ScopedOtaWork() {
    self_=xTaskGetCurrentTaskHandle();
    if(!self_||self_!=radioWorkTask().load())return;
    active_=true;
    if(radioWorkDepth()++==0)vTaskPrioritySet(self_,tskIDLE_PRIORITY);
  }
  ~ScopedOtaWork() {
    if(!active_||xTaskGetCurrentTaskHandle()!=self_)return;
    unsigned& depth=radioWorkDepth();
    if(depth&&--depth==0)vTaskPrioritySet(self_,kRadioWorkBasePriority);
  }
  ScopedOtaWork(const ScopedOtaWork&)=delete;
  ScopedOtaWork& operator=(const ScopedOtaWork&)=delete;
};
} // namespace pcota
