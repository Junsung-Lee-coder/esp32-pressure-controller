// pc_current.cpp -- see pc_current.h
#include "pc_current.h"
#include <math.h>

namespace pc {

static inline bool fin(float v) { return v == v && v - v == 0.0f; }   // NaN/Inf 아님 (-ffast-math 미사용 가정)

bool curPinInRange(float pin_mv) {
  return fin(pin_mv) && pin_mv >= kCurPinMinMv && pin_mv <= kCurPinMaxMv;
}

static bool settingsUsable(const Settings& st) {
  return fin(st.cur_mv_per_a) && st.cur_mv_per_a > 0.0f && fin(st.cur_divider) && st.cur_divider > 0.0f &&
         fin(st.cur_mid_mv) && fin(st.cur_zero_mv) && fin(st.trip_ma) && st.trip_ma > 0.0f;
}

CurrentQual currentQualOf(const CurrentSample& s, const Settings& st) {
  if (!s.valid || !curPinInRange(s.pin_mv) || !settingsUsable(st)) return CurrentQual::Invalid;
  return st.cur_zero_acquired ? CurrentQual::Zeroed : CurrentQual::Nominal;
}

float currentZeroMv(const Settings& st) { return st.cur_zero_acquired ? st.cur_zero_mv : st.cur_mid_mv; }

float currentSensorMv(float pin_mv, const Settings& st) { return pin_mv * st.cur_divider; }

float currentMa(float pin_mv, const Settings& st) {
  if (!settingsUsable(st) || !fin(pin_mv)) return NAN;
  return (currentSensorMv(pin_mv, st) - currentZeroMv(st)) * 1000.0f / st.cur_mv_per_a;
}

}  // namespace pc
