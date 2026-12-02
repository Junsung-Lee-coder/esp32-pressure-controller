#pragma once
// v0.1.50 SD diagnostic log, firmware glue. Default OFF on every boot; enabled only by the local console `sdlog on`.
//
// While OFF since boot: no ring memory, no logger task, no SPI3 setup and no SD mount or write exist at all. The first
// accepted `sdlog on` allocates one 8 KiB internal-RAM ring and creates the two tasks once per boot (never freed; repeated
// toggles reuse them). `sdlog off` drains, syncs, closes and unmounts; afterwards the tasks only poll a phase atomic.
//
// Bus/pins (board_profile.h): SD on VSPI = SPI3_HOST, SCK 18 / MISO 19 / MOSI 23 / CS 5. The panel uses SPI2_HOST
// (14/13/12/15/2), touch is bit-banged (25/32/39/33/36), servo 21, current ADC 35, I2C 27/22, STOP 0: no shared pin or
// SPI host. Mount (10 MHz, max_files 2, format_if_empty=false: a card is never formatted) happens only in the writer task.
// Program storage stays disabled (app.setSdPresent(false)), so the card is touched by nothing else.
//
// Tasks (outside NativeQualification: a logger failure can never hold or release control):
//   pc-sdlog-s  sampler, priority 1, core 0: bounded locked copies only, no storage access.
//   pc-sdlog-w  writer,  priority 0 (tskIDLE_PRIORITY), core 0: the only task touching the card; it time-slices with IDLE0,
//               so an SD busy-wait cannot starve the idle task or any control/sensor/console task.
#include <SPI.h>
#include <SD.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include "pc_sdlog.h"
#include "sdlog_posix_sink.h"
#include "sd_volume_native.h"
#include "sd_logger_glue.h"

namespace sdlognative {

static const uint32_t kRingBytes = 8192;
static const uint32_t kRtcMagic = 0x5D10C150u;

struct RtcHint {
  uint32_t magic, boot_count, boot_nonce, last_seq, last_t, run, active, crc;
};
RTC_NOINIT_ATTR static RtcHint rtc_hint;
static RtcHint prev_hint;
static bool prev_valid = false;
static uint32_t boot_nonce = 0, boot_count = 0;
static int reset_reason = 0;
static const char* fw_label = "";
static uint32_t fw_code = 0;

static uint32_t hintCrc(const RtcHint& h) {
  return pc::sdlog::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(RtcHint, crc));
}

// RFTEST: the mount/unmount bodies moved unchanged to sdbus::NativeVolume (sd_volume_native.h); the card is now shared with
// the remote-firmware cache through ONE owner token (sd_bus.h), so the logger mounts only when it acquires the bus.
static sdbus::LoggerGlue glue = {nullptr, nullptr};
static PosixSink sink("/sd/PCLOG", sdbus::loggerMount, sdbus::loggerUnmount, &glue);
static uint32_t clk(void*) { return millis(); }
static pc::sdlog::Controller* ctl = nullptr;
static TaskHandle_t task_s = nullptr, task_w = nullptr;

static size_t header(char* b, size_t cap, uint32_t seg, const char* file, uint32_t now, void*) {
  const int n = snprintf(b, cap,
      "{\"k\":\"H\",\"sch\":\"%s\",\"fw\":\"%s\",\"code\":%u,\"boot\":\"%08x\",\"bc\":%u,\"rr\":%d,\"ses\":%u,"
      "\"seg\":%u,\"file\":\"%s\",\"t\":%u,\"en\":\"usb_console\","
      "\"rtc\":{\"v\":%d,\"pb\":\"%08x\",\"pq\":%u,\"pt\":%u,\"pr\":%u,\"pa\":%u},"
      "\"cfg\":{\"am\":50,\"im\":500,\"sync\":1000,\"ring\":%u},\"spi\":{\"host\":\"VSPI\",\"sck\":18,\"miso\":19,\"mosi\":23,\"cs\":5,\"hz\":10000000}}",
      pc::sdlog::kSchema, fw_label, (unsigned)fw_code, (unsigned)boot_nonce, (unsigned)boot_count, reset_reason,
      ctl ? (unsigned)ctl->session() : 0u, (unsigned)seg, file, (unsigned)now, prev_valid ? 1 : 0,
      prev_valid ? (unsigned)prev_hint.boot_nonce : 0u, prev_valid ? (unsigned)prev_hint.last_seq : 0u,
      prev_valid ? (unsigned)prev_hint.last_t : 0u, prev_valid ? (unsigned)prev_hint.run : 0u, prev_valid ? (unsigned)prev_hint.active : 0u,
      (unsigned)kRingBytes);
  return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

static void onSample(uint32_t seq, uint32_t t, uint32_t run, bool active, void*) {
  rtc_hint.last_seq = seq; rtc_hint.last_t = t; rtc_hint.run = run; rtc_hint.active = active ? 1u : 0u;
  rtc_hint.crc = hintCrc(rtc_hint);
}

static void samplerTask(void*) { for (;;) { ctl->samplerStep(millis()); vTaskDelay(pdMS_TO_TICKS(10)); } }
static void writerTask(void*) { for (;;) { ctl->writerStep(millis()); vTaskDelay(pdMS_TO_TICKS(10)); } }

class NativePlatform : public pc::sdlog::Platform {
 public:
  bool prepare(uint8_t** mem, uint32_t* cap) override {
    uint8_t* m = (uint8_t*)heap_caps_malloc(kRingBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!m) return false;
    TaskHandle_t w = nullptr, s = nullptr;
    if (xTaskCreatePinnedToCore(writerTask, "pc-sdlog-w", 5120, nullptr, tskIDLE_PRIORITY, &w, 0) != pdPASS) { heap_caps_free(m); return false; }
    if (xTaskCreatePinnedToCore(samplerTask, "pc-sdlog-s", 4096, nullptr, 1, &s, 0) != pdPASS) {
      vTaskDelete(w);   // it only polled the Off phase; it never touched the card
      heap_caps_free(m);
      return false;
    }
    task_w = w; task_s = s;
    *mem = m; *cap = kRingBytes;
    return true;
  }
};
static NativePlatform platform;

// setup(): identity only. No allocation, no task, no SPI/SD call.
inline void begin(pc::App& app, const char* fw, uint32_t code) {
  glue.bus = &sdbus::bus(); glue.sink = &sink;   // RFTEST bus first constructed here, in setup(), before any task
  fw_label = fw; fw_code = code;
  reset_reason = (int)esp_reset_reason();
  prev_valid = rtc_hint.magic == kRtcMagic && rtc_hint.crc == hintCrc(rtc_hint);
  if (prev_valid) prev_hint = rtc_hint;
  boot_count = prev_valid ? prev_hint.boot_count + 1 : 1;
  boot_nonce = esp_random();
  rtc_hint.magic = kRtcMagic; rtc_hint.boot_count = boot_count; rtc_hint.boot_nonce = boot_nonce;
  rtc_hint.last_seq = 0; rtc_hint.last_t = 0; rtc_hint.run = 0; rtc_hint.active = 0; rtc_hint.crc = hintCrc(rtc_hint);
  pc::sdlog::SamplerConfig sc; sc.active_ms = 50; sc.idle_ms = 500; sc.status_ms = 2000;
  static pc::sdlog::Controller c(app, sink, platform, clk, nullptr, header, nullptr, sc);
  ctl = &c;
  c.setSampleHook(onSample, nullptr);   // RTC RAM only; called only while a session samples
}

inline bool command(int argc, char** argv, uint32_t line_epoch, uint32_t now, char* out, size_t cap) {
  if (!ctl) return false;
  pc::sdlog::NativeInfo ni;
  ni.boot = boot_nonce; ni.boot_count = boot_count; ni.reset_reason = reset_reason;
  ni.file_index = sink.last_index.load(); ni.sink_errno = sink.last_errno.load();
  if (task_s) ni.stack_free_s = (int32_t)uxTaskGetStackHighWaterMark(task_s);   // bytes never used (IDF: StackType_t = uint8_t)
  if (task_w) ni.stack_free_w = (int32_t)uxTaskGetStackHighWaterMark(task_w);
  return pc::sdlog::consoleCommand(*ctl, argc, argv, line_epoch, now, &ni, out, cap);
}

}  // namespace sdlognative
