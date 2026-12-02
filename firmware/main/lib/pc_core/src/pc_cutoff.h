// pc_cutoff.h -- R22J195 device-owned Manual auto-stop: the one-shot output cutoff that runs from a hardware timer interrupt.
//
// Why here and not in Engine::tick: the fault this exists for is a stalled GUI, control or serial task. The state machine below is driven
// only by the timer alarm; nothing in it waits for a task, the state lock, the output gate or the host. It takes no lock, calls no function,
// allocates nothing and touches no flash-resident data once it is force-inlined into the IRAM handler (src/main.cpp), and the host tests
// run the same code through a register-model Soc.
//
// Soc contract (static, force-inlined on the target, no out-of-line callee):
//   uint64_t now(bool* ok)      free-running 1 MHz up-counter; *ok=false when the latch did not settle
//   void alarmAt(uint64_t t)    program the one-shot alarm and enable it
//   void alarmOff() / ackIrq()
//   bool alarmPending(uint64_t t)  readback: enabled, running, counting up, this alarm value
//   void ledcNeutral(uint32_t duty)  neutral duty at the next PWM period boundary, by the channel registers
//   void padLow()               GPIO21 out of the LEDC route and driven low (the state a detach leaves)
//
// Sequence (STOP's own neutral-then-detach, without its tasks):
//   arm      Idle -> Armed; alarm at start + limit
//   alarm 1  Armed -> Neutral; neutral duty; alarm at + hold       directional PWM ends at the next period boundary
//   alarm 2  Neutral -> Detached; pad low                          no pulses at all, also if the control task never runs again
//   release  (owner, after its own detach) -> Idle
// A write racing the alarm cannot win: the alarm latches the state BEFORE its register writes and the HAL write path reads the state AFTER
// its register writes (gate() + enforce() in Servo::servoUs), so either the writer sees the latch and cuts the pad, or the alarm's writes
// come after the writer's. The counter comparison refuses a stale alarm of an earlier arm: an early cutoff cannot happen.
#pragma once
#include <stdint.h>
namespace pc {

enum CutoffState : uint32_t { kCutIdle = 0, kCutArmed = 1, kCutNeutral = 2, kCutDetached = 3, kCutProbe = 4 };
#define PC_CUT_INLINE inline __attribute__((always_inline))

template <class Soc> class OutputCutoff {
  // alarms set closer than this are treated as due. An alarm value already reached fires at once when enabled, and firing disables it (IDF v4.4.7 timer document)
  static constexpr uint32_t kMinAheadUs = 50;
  volatile uint32_t state_ = kCutIdle;
  volatile uint32_t fires_ = 0, late_us_ = 0xFFFFFFFFu;
  volatile bool ready_ = false;
  uint64_t deadline_ = 0, detach_at_ = 0;
  uint32_t duty_ = 0, hold_us_ = 0;
  PC_CUT_INLINE bool cas(uint32_t from, uint32_t to) { return __atomic_compare_exchange_n(&state_, &from, to, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST); }
  PC_CUT_INLINE uint32_t state() const { return __atomic_load_n(&state_, __ATOMIC_SEQ_CST); }
  PC_CUT_INLINE void cutNow() { Soc::alarmOff(); (void)cas(kCutArmed, kCutDetached); (void)cas(kCutNeutral, kCutDetached); Soc::padLow(); }
 public:
  // ---- the interrupt (no callee once inlined; see the file header) ----
  PC_CUT_INLINE void onAlarm() {
    Soc::ackIrq();
    bool ok = false;
    const uint64_t t = Soc::now(&ok);
    const uint32_t st = state();
    if (st == kCutProbe) {
      if (ok && t + kMinAheadUs < deadline_) { Soc::alarmAt(deadline_); return; }
      late_us_ = ok ? (uint32_t)(t - deadline_) : 0xFFFFFFFFu;
      (void)cas(kCutProbe, kCutIdle);
      return;
    }
    if (st == kCutArmed) {
      if (ok && t + kMinAheadUs < deadline_) { Soc::alarmAt(deadline_); return; }   // a stale alarm: never early
      if (!ok) { late_us_ = 0xFFFFFFFFu; fires_ = fires_ + 1; cutNow(); return; }   // no clock to place the second alarm: go straight to the end state. Lateness unknown (R22J216)
      const uint64_t base = t > deadline_ ? t : deadline_;
      detach_at_ = base + hold_us_;
      if (!cas(kCutArmed, kCutNeutral)) return;                                     // disarmed or released first
      late_us_ = t > deadline_ ? (uint32_t)(t - deadline_) : 0u;
      fires_ = fires_ + 1;
      Soc::ledcNeutral(duty_);
      Soc::alarmAt(detach_at_);
      return;
    }
    if (st == kCutNeutral) {
      if (ok && t + kMinAheadUs < detach_at_) { Soc::alarmAt(detach_at_); return; }
      if (cas(kCutNeutral, kCutDetached)) Soc::padLow();
    }
  }
  // ---- owner / task context ----
  void setReady(bool on) { ready_ = on; }
  bool ready() const { return ready_; }
  PC_CUT_INLINE uint32_t stateNow() const { return state(); }
  uint32_t fires() const { return fires_; }
  uint32_t lateUs() const { return late_us_; }
  // Boot capability: one alarm through the real interrupt route, with no output register touched. The caller waits, then checks probeDone().
  bool probeStart(uint32_t us) {
    bool ok = false; const uint64_t t = Soc::now(&ok);
    if (!ok || state() != kCutIdle) return false;
    Soc::alarmOff(); Soc::ackIrq(); deadline_ = t + us; late_us_ = 0xFFFFFFFFu;
    if (!cas(kCutIdle, kCutProbe)) return false;
    Soc::alarmAt(deadline_);
    return true;
  }
  bool probeDone() { if (state() == kCutIdle && late_us_ != 0xFFFFFFFFu) return true; Soc::alarmOff(); __atomic_store_n(&state_, (uint32_t)kCutIdle, __ATOMIC_SEQ_CST); return false; }
  // Fresh start only. Refuses unless idle, so a retiring cutoff can never be re-armed under an old run.
  bool arm(uint32_t limit_ms, uint32_t neutral_duty, uint32_t hold_ms) {
    if (!ready_ || state() != kCutIdle) return false;
    bool ok = false; const uint64_t t = Soc::now(&ok);
    if (!ok) return false;
    Soc::alarmOff(); Soc::ackIrq();
    deadline_ = t + (uint64_t)limit_ms * 1000u; duty_ = neutral_duty; hold_us_ = hold_ms * 1000u; detach_at_ = deadline_ + hold_us_;
    if (!cas(kCutIdle, kCutArmed)) return false;
    Soc::alarmAt(deadline_);
    if (Soc::alarmPending(deadline_)) return true;
    // The hardware did not take it, or the alarm already fired inside this window and moved Armed on to Neutral or Detached: no run without its deadline, and either way
    // the caller has written nothing under this arm, so nothing is left for a fired state to own. R22J216: always back to Idle (R22J195 left a fired state stranded here).
    // Idle first: an interrupt from here on finds nothing to do and programs nothing. The caller detaches if it believes the output attached, because the pad may be cut.
    __atomic_store_n(&state_, (uint32_t)kCutIdle, __ATOMIC_SEQ_CST);
    Soc::alarmOff(); Soc::ackIrq();
    return false;
  }
  // True: nothing fired and nothing remains armed. False: the cutoff already owns the output; the owner retires it with release().
  bool disarm() {
    if (cas(kCutArmed, kCutIdle)) { Soc::alarmOff(); Soc::ackIrq(); return true; }
    return state() == kCutIdle;
  }
  void release() { Soc::alarmOff(); Soc::ackIrq(); __atomic_store_n(&state_, (uint32_t)kCutIdle, __ATOMIC_SEQ_CST); }
  bool fired() const { const uint32_t s = state(); return s == kCutNeutral || s == kCutDetached; }
  // The write path's question, asked before AND after its register writes. Also true past the deadline while the alarm is still masked or
  // delayed, so a late interrupt cannot admit a late write.
  PC_CUT_INLINE bool gate() const {
    const uint32_t s = state();
    if (s == kCutNeutral || s == kCutDetached) return true;
    if (s != kCutArmed) return false;
    bool ok = false; const uint64_t t = Soc::now(&ok);
    return !ok || t >= deadline_;
  }
  PC_CUT_INLINE void enforce() { cutNow(); }   // a write raced the latch: nothing it did may reach the pad
  // R22J213 owner side, evidence only: what remains of the armed time now. 0 past the deadline, or with no clock to read.
  uint32_t leftUs() const { bool ok = false; const uint64_t t = Soc::now(&ok); return ok && t < deadline_ ? (uint32_t)(deadline_ - t) : 0u; }
};

}  // namespace pc
