// pc_current.h -- 서보 전류(ACS712-05B 급, 공칭 환산) 계산과 방향성 끝점(트립) 래치.
// 순수 함수/POD. 구동기·시간·락 의존 없음. 환산은 항상 NOMINAL(공칭)이며 실측 보정이라고 주장하지 않는다.
//   sensor_mv = pin_mv * settings.cur_divider
//   zero_mv   = cur_zero_acquired ? cur_zero_mv : cur_mid_mv
//   I_mA      = (sensor_mv - zero_mv) * 1000 / cur_mv_per_a      (곱셈 먼저: 임계값 경계 정밀도)
// 트립 = 방향성 끝점 정보(오류 아님): |I| >= trip_ma (경계 포함).
#pragma once
#include "pc_hal.h"
#include "pc_types.h"

namespace pc {

static const float kCurPinMinMv = 200.0f;    // 이 범위 밖 핀 전압은 Invalid (레일/단선)
static const float kCurPinMaxMv = 3250.0f;

inline int dirIdx(Dir d) { return d == Dir::Open ? 1 : 0; }
inline Dir dirOpp(Dir d) { return d == Dir::Open ? Dir::Close : Dir::Open; }

bool curPinInRange(float pin_mv);                                  // 유한 && [200, 3250] (경계 포함)
CurrentQual currentQualOf(const CurrentSample& s, const Settings& st);   // Invalid / Zeroed / Nominal
float currentZeroMv(const Settings& st);
float currentSensorMv(float pin_mv, const Settings& st);
float currentMa(float pin_mv, const Settings& st);                 // 설정이 비정상이면 NaN
inline bool isTrip(float ma, float trip_ma) { return (ma >= trip_ma) || (-ma >= trip_ma); }

// Main115 (Jun: "모터는 돌입전류가 있을 수밖에 없으니 펌웨어는 이것도 고려해야 해."): startup current vs. end stop, for the Manual direct
// operations only. Three separate things:
//   protection  the output is cut at the first sample the policy does not tolerate (trip_ma; hard_ma at once, if qualified)
//   startup     an over-threshold current before this drive has shown RUNNING below the threshold is a startup current: a protective end
//               (DirectOutcome::StartCurrent / HardCurrent) that latches this direction like the endpoint latch, but is never an endpoint credit
//   endpoint    only a drive with running evidence whose current then stays over the threshold for dwell_ms is the endpoint
// Running evidence: a valid sample taken INSIDE a coherent native bracket that had this operation's directional normal width selected
// (CurrentSample provenance 1, drive_kind 1, drive_dir != 0), at least startup_ms after the operation's first applied edge, below
// trip_ma - hyst_ma. Over-threshold time can only be TOLERATED (ride-through in the startup phase, dwell after running evidence) when a
// hard ceiling above trip_ma is qualified; otherwise ride_ms and dwell_ms are not used (no current above trip_ma is ever allowed).
// Every value is a HARDWARE PARAMETER (inrush duration and peak, sustained stall level and dwell, the hard electrical ceiling of the actual
// motor / driver / supply). None is qualified: kStartPolicyUnqualified (all zero) is what the firmware uses, i.e. 114's protection timing
// in the legacy startup-policy helper. General Engine protection does not use
// its tolerance to authorize output, and cannot grant an ordinary endpoint.
// Saved-400 has its own separately bounded endpoint policy.
struct StartPolicy {
  uint16_t startup_ms = 0;  // after the first applied edge: no running evidence before this, and an over-threshold here is never an endpoint
  uint16_t ride_ms = 0;     // over-threshold time tolerated per direction during the startup phase (a finite budget, see StartGuard)
  uint16_t dwell_ms = 0;    // after running evidence: over-threshold time required before the endpoint credit
  float hyst_ma = 0.0f;     // the over-threshold state ends only below trip_ma - hyst_ma
  float hard_ma = 0.0f;     // a qualified hard electrical ceiling (> trip_ma); 0 or <= trip_ma: none
};
static const uint16_t kStartPolicyMaxMs = 1000;   // implementation bound on each time value (finite), not a hardware value
inline StartPolicy kStartPolicyUnqualified() { return StartPolicy(); }
inline bool startPolicyValid(const StartPolicy& p, float trip_ma) {
  const bool fin = p.hyst_ma == p.hyst_ma && p.hard_ma == p.hard_ma && p.hyst_ma - p.hyst_ma == 0.0f && p.hard_ma - p.hard_ma == 0.0f;
  return fin && p.startup_ms <= kStartPolicyMaxMs && p.ride_ms <= kStartPolicyMaxMs && p.dwell_ms <= kStartPolicyMaxMs &&
         p.hyst_ma >= 0.0f && p.hyst_ma < trip_ma && p.hard_ma >= 0.0f;
}
// The policy as it can be used at this trip_ma: without a qualified ceiling nothing over the threshold is tolerated.
inline StartPolicy startPolicyEffective(const StartPolicy& p, float trip_ma) {
  StartPolicy e = p;
  if (!(p.hard_ma > trip_ma)) { e.ride_ms = 0; e.dwell_ms = 0; e.hard_ma = 0.0f; }
  return e;
}
enum StartVerdict : uint8_t { kSvBelow = 0, kSvTolerated, kSvEndpoint, kSvStartCurrent, kSvHardCurrent };
// One direct operation's startup / end-stop classification of its in-window valid samples (pure; times are wrap-safe uint32 differences).
// ride_left is the per-direction startup budget owned by the Engine: consumed by tolerated startup over-threshold time, replenished ONLY by
// running evidence -- never by a new request, STOP, a restart or a direction change.
class StartGuard {
 public:
  void begin(uint32_t t_first) { *this = StartGuard(); begun_ = true; t_first_ = t_first; }
  bool begun() const { return begun_; }
  uint32_t tFirst() const { return t_first_; }
  bool ran() const { return ran_; }
  uint32_t overMs() const { return over_ms_; }
  StartVerdict eval(uint32_t t, float a, bool attributed, float trip_ma, const StartPolicy& p, uint16_t* ride_left) {
    const uint32_t e = t - t_first_;
    const uint32_t dt = have_ ? t - last_ : 0u;
    have_ = true; last_ = t;
    if (p.hard_ma > 0.0f && a >= p.hard_ma) return kSvHardCurrent;
    const bool high = a >= trip_ma, low = a < trip_ma - p.hyst_ma;
    if (over_) {   // the interval since the previous sample was spent over the threshold
      over_ms_ += dt;
      if (ran_) run_over_ms_ += dt;
      else *ride_left = *ride_left > dt ? (uint16_t)(*ride_left - dt) : (uint16_t)0;
    }
    if (over_ && low) over_ = false;
    else if (!over_ && high) over_ = true;
    if (!over_) {
      if (low) { if (!below_) { below_ = true; below_since_ = t; } } else below_ = false;   // inside the hysteresis band: no recovery
      if (low && attributed && !ran_ && e >= p.startup_ms) { ran_ = true; *ride_left = p.ride_ms; }   // running evidence: the budget refills
      if (ran_ && below_ && t - below_since_ >= p.dwell_ms) run_over_ms_ = 0;                      // a recovery longer than dwell
      return kSvBelow;
    }
    below_ = false;
    if (ran_) return run_over_ms_ >= p.dwell_ms ? kSvEndpoint : kSvTolerated;
    if (e < p.startup_ms && p.ride_ms > 0 && *ride_left > 0) return kSvTolerated;   // p is the EFFECTIVE policy: no ceiling, no ride
    return kSvStartCurrent;
  }
 private:
  bool begun_ = false, have_ = false, ran_ = false, over_ = false, below_ = false;
  uint32_t t_first_ = 0, last_ = 0, below_since_ = 0, over_ms_ = 0, run_over_ms_ = 0;
};

// 방향별 끝점 래치. blocked[d] 는 "반대 방향 펄스가 실제로 인가될 때"만 해제된다(타이머 없음).
// Main115: the same latch also carries the protective start-current block (protects[d]); both release by the same rule, but only trips[d]
// counts endpoints. why(d): kEpEndpoint / kEpProtect for the current block.
enum EndpointWhy : uint8_t { kEpNone = 0, kEpEndpoint = 1, kEpProtect = 2 };
class EndpointLatch {
 public:
  EndpointLatch() { reset(); }
  void reset() {
    for (int i = 0; i < 2; i++) { blocked_[i] = false; trips_[i] = 0; protects_[i] = 0; refs_[i] = 0; why_[i] = kEpNone; }
    high_detached_ = 0; hi_prev_ = false; peak_ma_ = 0.0f;
  }
  bool blocked(Dir d) const { return blocked_[dirIdx(d)]; }
  uint32_t trips(Dir d) const { return trips_[dirIdx(d)]; }
  uint32_t protects(Dir d) const { return protects_[dirIdx(d)]; }
  // Main116: completed endpoint backoffs of direction d ("그 뒤 끝점으로 설정"): the backed-off position is d's logical endpoint reference.
  // Counted only after the backoff's output was stopped; the latch itself was set at the detection (latchEndpoint). Not a position.
  uint32_t refs(Dir d) const { return refs_[dirIdx(d)]; }
  void commitRef(Dir d) { blocked_[dirIdx(d)] = true; why_[dirIdx(d)] = kEpEndpoint; refs_[dirIdx(d)]++; }
  uint8_t why(Dir d) const { return blocked_[dirIdx(d)] ? why_[dirIdx(d)] : (uint8_t)kEpNone; }
  uint32_t highDetached() const { return high_detached_; }
  float peakMa() const { return peak_ma_; }
  void resetPeak() { peak_ma_ = 0.0f; }

  // d 방향 펄스가 실제로 인가되었다 -> 반대쪽 끝점을 벗어난 것으로 보고 반대 방향 래치 해제.
  void onPulseApplied(Dir d) { blocked_[dirIdx(dirOpp(d))] = false; }
  // 구동 중 유효 샘플. 트립이면 true (blocked[d] 래치, trips[d]++).
  bool evalDriving(Dir d, float ma, float trip_ma) {
    observe(ma);
    if (!isTrip(ma, trip_ma)) return false;
    latchEndpoint(d);
    return true;
  }
  void observe(float ma) { float a = ma < 0 ? -ma : ma; if (a > peak_ma_) peak_ma_ = a; }
  void latchEndpoint(Dir d) { blocked_[dirIdx(d)] = true; trips_[dirIdx(d)]++; why_[dirIdx(d)] = kEpEndpoint; }
  void latchProtect(Dir d) { blocked_[dirIdx(d)] = true; protects_[dirIdx(d)]++; why_[dirIdx(d)] = kEpProtect; }
  // 비구동 중 유효 샘플: 높은 전류는 끝점 증거도 오류도 아니다. 상승 에지 단위로 따로 센다.
  void evalIdle(float ma, float trip_ma) {
    bool hi = isTrip(ma, trip_ma);
    if (hi && !hi_prev_) high_detached_++;
    hi_prev_ = hi;
  }

 private:
  bool blocked_[2];
  uint32_t trips_[2];
  uint32_t protects_[2];
  uint32_t refs_[2];
  uint8_t why_[2];
  uint32_t high_detached_;
  bool hi_prev_;
  float peak_ma_;
};

}  // namespace pc
