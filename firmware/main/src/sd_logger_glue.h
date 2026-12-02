#pragma once
// sd_logger_glue.h -- private bench RFTEST: the v0.1.50 logger's PosixSink mount/unmount callbacks routed through the SD bus.
// The qualified logger (pc_sdlog.{h,cpp}) is unchanged: its writer task still mounts lazily, pauses (sync, close, unmount) for
// an App OTA hold and retries a refused mount after remount_ms. A mount refused because the cache holds the card is reported
// as errno EBUSY in `sdlog status` (no-card keeps the v0.1.50 report). Unmount passes the sink's real open-file count.
#include <errno.h>
#include "sd_bus.h"
#include "sdlog_posix_sink.h"

namespace sdbus {

struct LoggerGlue { Bus* bus; sdlognative::PosixSink* sink; };

inline bool loggerMount(void* ctx) {
  LoggerGlue* g = static_cast<LoggerGlue*>(ctx);
  if (!g || !g->bus) return false;
  const Result r = g->bus->acquire(kLogger);
  if (r == kOk) return true;
  if (r == kBusy && g->sink) g->sink->last_errno.store(EBUSY);
  return false;
}
inline void loggerUnmount(void* ctx) {
  LoggerGlue* g = static_cast<LoggerGlue*>(ctx);
  if (g && g->bus) g->bus->release(kLogger, g->sink ? g->sink->openHandles() : 0u);
}

}  // namespace sdbus
