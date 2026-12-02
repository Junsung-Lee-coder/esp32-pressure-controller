#pragma once
// Explicit Linux BLE compatibility image. Wi-Fi/ESP-NOW/OTA uploader are NOT linked into this profile.
// Do not imply Linux Bluetooth can exercise ESP-NOW, or flash this profile as an OTA-capable controller.
#include <esp_ota_ops.h>
namespace native3 {
static std::atomic<uint32_t> controlBeat(0);static bool pending=false;static uint32_t healthAt=0;
static void healthBegin(){esp_ota_img_states_t st;const auto*r=esp_ota_get_running_partition();if(r&&esp_ota_get_state_partition(r,&st)==ESP_OK&&st==ESP_OTA_IMG_PENDING_VERIFY){pending=app.maintenanceEnter();healthAt=millis();}}
static void task(void*){for(;;){nativeQualification.beat(pc::NativeQualification::Radio,millis());if(pending&&millis()-healthAt>=5000&&controlBeat.load()>healthAt&&millis()-controlBeat.load()<100){pc::Snapshot s;app.getSnapshot(&s);if(!s.servo_attached&&esp_ota_mark_app_valid_cancel_rollback()==ESP_OK){pending=false;app.maintenanceExit();}}vTaskDelay(pdMS_TO_TICKS(20));}}
static bool command(int n,char**a,char*out,size_t cap){if(n!=2||strcmp(a[1],"identity"))return false;const auto*d=esp_ota_get_app_description();char h[65];const char*x="0123456789abcdef";for(int i=0;i<32;++i){h[i*2]=x[d->app_elf_sha256[i]>>4];h[i*2+1]=x[d->app_elf_sha256[i]&15];}h[64]=0;snprintf(out,cap,"{\"version\":\"%s\",\"transport\":\"BLE-TEST\",\"ota\":false,\"output_enabled\":false,\"elf_sha256\":\"%s\",\"heap\":%u,\"min_heap\":%u}",kVersion,h,ESP.getFreeHeap(),ESP.getMinFreeHeap());return true;}
static void drawMaintenance(bool=false){ui.tick(millis());}
static void panelTest(){}
}
