// C3-only RTC watchdog shim for remote/xiao_remote (see src/ota_boot_guard_c3.h). Compiled as C: the esp32c3 mwdt_ll.h
// that hal/wdt_hal.h includes is not valid C++ in IDF 4.4.
#include <sdkconfig.h>
#if CONFIG_IDF_TARGET_ESP32C3
#include <stdbool.h>
#include <stdint.h>
#include "hal/wdt_hal.h"
static wdt_hal_context_t s_rwdt;
bool pcboot_rwdt_arm(uint32_t ticks){
 wdt_hal_init(&s_rwdt,WDT_RWDT,0,false); // disables other RWDT stages; leaves MWDTs alone
 wdt_hal_write_protect_disable(&s_rwdt);
 wdt_hal_config_stage(&s_rwdt,WDT_STAGE0,ticks,WDT_STAGE_ACTION_RESET_RTC);
 wdt_hal_feed(&s_rwdt);wdt_hal_enable(&s_rwdt);
 wdt_hal_write_protect_enable(&s_rwdt);
 return wdt_hal_is_enabled(&s_rwdt);
}
void pcboot_rwdt_feed(void){wdt_hal_write_protect_disable(&s_rwdt);wdt_hal_feed(&s_rwdt);wdt_hal_write_protect_enable(&s_rwdt);}
void pcboot_rwdt_disable(void){wdt_hal_write_protect_disable(&s_rwdt);wdt_hal_disable(&s_rwdt);wdt_hal_write_protect_enable(&s_rwdt);}
#endif
