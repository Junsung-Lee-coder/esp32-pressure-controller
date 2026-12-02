#pragma once
// ota_boot_guard_c3.h -- XIAO ESP32-C3 copy of src/ota_boot_guard.h (same policy, milestones and calls order);
// only the RTC-watchdog HAL access goes through src/pcboot_rwdt_c3.c.
#if !CONFIG_IDF_TARGET_ESP32C3
#error "C3 only"
#endif
// The early Arduino hook owns an RTC hardware watchdog ONLY for PENDING_VERIFY.
// Normal boots leave the platform watchdog configuration untouched.
#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <sdkconfig.h>
#include <soc/rtc.h>
// C3: hal/wdt_hal.h is C-only in IDF 4.4 -> src/pcboot_rwdt_c3.c
extern "C" { bool pcboot_rwdt_arm(uint32_t ticks); void pcboot_rwdt_feed(void); void pcboot_rwdt_disable(void); }
#include <atomic>
namespace pcboot {
static const uint32_t HEALTH_MIN_MS = 5000;
static const uint32_t CONTROL_FRESH_MS = 100;
// Retain the SDK's boot allowance plus the product's existing health interval.
// Only four increasing startup milestones may feed this independent hardware timer.
static const uint32_t STALL_MS = CONFIG_BOOTLOADER_WDT_TIME_MS + HEALTH_MIN_MS;
static const uint8_t MAIN_READY = 4;
static std::atomic<bool> guarded(false);
static std::atomic<uint8_t> milestone(0);
inline void rollback() {
 esp_ota_mark_app_invalid_rollback_and_reboot();
 // Invalidation may return on SDK failure/no fallback. Never treat that as health.
 // Reset while PENDING_VERIFY remains durable; the armed RTC timer also survives a stuck call.
 esp_restart();
}
inline bool defer() {
 const esp_partition_t* run=esp_ota_get_running_partition();esp_ota_img_states_t state;
 if(run&&esp_ota_get_state_partition(run,&state)==ESP_OK&&state==ESP_OTA_IMG_PENDING_VERIFY){
  // IDF4.4's legacy soc/rtc_wdt.h is not supported on S3. Use the same
  // cross-target HAL and RTC slow-clock conversion as esp_restart_noos().
  const uint64_t ticks=uint64_t(STALL_MS)*rtc_clk_slow_freq_get_hz()/1000;
  if(!ticks||ticks>UINT32_MAX){rollback();return true;}
  milestone.store(0);guarded.store(true);
  if(!pcboot_rwdt_arm(uint32_t(ticks)))rollback();
 }
 return true; // Never let initArduino accept before the product health gate.
}
inline void progress(uint8_t stage) {
 if(!guarded.load()||!stage||stage>MAIN_READY)return;
 uint8_t old=milestone.load();
 while(stage>old){if(milestone.compare_exchange_weak(old,stage)){
  pcboot_rwdt_feed();return;
 }}
}
inline bool ready(){return guarded.load()&&milestone.load()>=MAIN_READY;}
inline void confirmed(){
 // Only the caller observing successful SDK VALID persistence may call this.
 if(!guarded.exchange(false))return;
 pcboot_rwdt_disable();
}
}
