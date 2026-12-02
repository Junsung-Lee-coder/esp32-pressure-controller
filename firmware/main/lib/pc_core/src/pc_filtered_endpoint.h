#pragma once
#include <math.h>
#include <stdint.h>

// Core minimal variant: no special production direct-travel routing keyed to spd_max_us==400.
// Keep MotionCurrentLpf for ordinary current filtering; special 400-us RMT/filtered-endpoint
// routing stays disabled and cannot be re-enabled under PC_CORE_MINIMAL=1.
#include "pc_types.h"
#if PC_CORE_MINIMAL
#undef PC_FILTERED_ENDPOINT400_PRODUCT
#define PC_FILTERED_ENDPOINT400_PRODUCT 0
#undef PC_FILTERED_ENDPOINT400_TRIAL
#define PC_FILTERED_ENDPOINT400_TRIAL 0
#undef PC_ENDPOINT400_RMT
#define PC_ENDPOINT400_RMT 0
#else
#ifndef PC_FILTERED_ENDPOINT400_PRODUCT
#define PC_FILTERED_ENDPOINT400_PRODUCT 0
#endif
#ifndef PC_FILTERED_ENDPOINT400_TRIAL
#define PC_FILTERED_ENDPOINT400_TRIAL 0
#endif
#define PC_ENDPOINT400_RMT (PC_FILTERED_ENDPOINT400_PRODUCT || PC_FILTERED_ENDPOINT400_TRIAL)
#endif

namespace pc {
// Installation-specific policy, not a component rating or permission to run it on a device.
// Observed acquisition spacing was 4–6 ms. Twelve ms permits up to twice that
// spacing, 20 ms lets startup settle, and 15 ms needs consecutive high samples.
constexpr uint32_t kFeFreshMs = 12, kFeWarmMs = 20, kFeDwellMs = 15;
constexpr uint32_t kFeTrialWallMs = 575; // one-shot comparator, not a full stroke
// First whole-second request cap above the retained 11.177 s GUI Open terminal
// observation; a product watchdog, not a rating or validated 400 us exposure.
constexpr uint32_t kFeTravelWallMs = 12000;
// Historical directional setting, not an electrical rating. In ordinary 400 us
// travel it bounds the qualified magnitude LPF, not individual conversions.
constexpr float kFeProtectionMa = 1500.0f;
constexpr float kFeHystMa = 100.0f;
constexpr float kFeTauMs = 20.0f; // same time constant as trace; not the trace's state

// One control magnitude history, including idle: no edge can create a clean
// seed. A seed alone is never usable. Qualification restarts after a gap or
// invalid sample. Bound a sample's step weight by requiring dt < 20 ms.
struct MotionCurrentLpf {
  float ma = 0.0f;
  uint32_t first = 0, last = 0, seq = 0;
  uint8_t count = 0;
  bool ready = false;
  bool push(uint32_t t, uint32_t s, float magnitude) {
    const uint32_t dt = t - last;
    const bool gap = count && (s != seq + 1u || !dt || dt >= kFeWarmMs);
    if (gap || !isfinite(magnitude)) { count = 0; ready = false; }
    if (!isfinite(magnitude)) return gap;
    if (!count) { ma = magnitude; first = t; }
    else ma += (1.0f - expf(-(float)dt / kFeTauMs)) * (magnitude - ma);
    last = t; seq = s;
    if (count < 3) ++count;
    ready = ready || (count >= 3 && t - first >= kFeWarmMs);
    return gap;
  }
};

// Owner-local. Only coherent samples of the current operation's ordinary
// selected width reach update(). The owner fails closed on continuity breaks.
struct FilteredEndpoint {
  enum Verdict { Continue, StartupHigh, Hit, Discontinuity };
  float ma = 0.0f;
  uint32_t last = 0, seq = 0, high_since = 0, over_ms = 0;
  bool seeded = false, running_evidence = false, high = false;

  Verdict update(uint32_t t, uint32_t s, float abs_ma, uint32_t applied, float threshold) {
    if (!seeded) { ma = abs_ma; seeded = true; }
    else {
      const uint32_t dt = t-last;
      if (s != seq+1u || !dt || dt >= kFeFreshMs) return Discontinuity;
      ma += (1.0f-expf(-(float)dt/kFeTauMs))*(abs_ma-ma);
    }
    last = t; seq = s;
    if (t-applied < kFeWarmMs) return Continue;
    if (!running_evidence) {
      if (ma >= threshold) return StartupHigh;
      running_evidence = ma < threshold-kFeHystMa;
      return Continue;
    }
    // Require consecutive observations at or above the decision threshold;
    // falling even into the running-evidence band cancels the whole dwell.
    if (ma < threshold) { high = false; over_ms = 0; return Continue; }
    if (!high) { high = true; high_since = t; }
    over_ms = t-high_since;
    return over_ms >= kFeDwellMs ? Hit : Continue;
  }
};
} // namespace pc
