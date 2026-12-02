// ui_util.h -- tiny helpers shared by the UI sources.
#pragma once
#include <stdarg.h>
#include <stdio.h>
#include <stddef.h>
#include <stdint.h>

namespace pc {
namespace ui {

inline bool finiteVal(float v) { return v == v && v > -1e30f && v < 1e30f; }
// Display-only half-mm codes cover -10000 .. 22000 mmH2O, without
// growing the framebuffer arrays. Missing stays distinct from zero; axis math
// consumes quarter-mm units, and retained samples remain full-precision floats.
static const long kGraphOffsetMm = 6000;
inline int16_t graphQuarter(float v) {
  if (!(v == v)) return (int16_t)-32768;
  float x=(v-(float)kGraphOffsetMm)*2.0f;
  if (x>32000.0f) x=32000.0f;
  if (x< -32000.0f) x= -32000.0f;
  return (int16_t)(x>=0?x+0.5f:x-0.5f);
}
inline long graphQuarterMm4(int16_t q) { return (long)q * 2 + kGraphOffsetMm * 4; }
inline float safeClamp(float v, float lo, float hi) { return !finiteVal(v) ? lo : (v < lo ? lo : (v > hi ? hi : v)); }

// snprintf wrapper: always NUL-terminates, truncation is intentional (fixed buffers), checked against the
// printf format attribute but opaque to the compiler's truncation analysis.
#if defined(__GNUC__)
__attribute__((format(printf, 3, 4)))
#endif
inline int ufmt(char* out, size_t cap, const char* fmt, ...) {
  if (cap == 0) return 0;
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(out, cap, fmt, ap);
  va_end(ap);
  out[cap - 1] = 0;
  return n;
}

}  // namespace ui
}  // namespace pc
