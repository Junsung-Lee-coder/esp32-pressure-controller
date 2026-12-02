// pc_hal.h -- 엔진이 쓰는 최소 하드웨어 인터페이스 (펌웨어: LEDC/GPIO21, 호스트: 기록 가짜)
#pragma once
#include "pc_types.h"
namespace pc {

// R22E: source-accurate output evidence of the servo PWM path (firmware HAL: LEDC channel 0 on GPIO21).
//  * cfg_* / timer_hz / res_bits / duty / out_sel / out_en / in_en / int_type are REGISTER evidence: the peripheral and GPIO-matrix
//    configuration read back after a write. They say what the chip is configured to emit, not what the pin or shaft did.
//  * rises / falls / w_*_us / period_us / last_rise_age_us are on-chip PAD-INPUT evidence: the GPIO21 input buffer (re-enabled after
//    every LEDC attach, which leaves the output routing untouched) sampled by the GPIO edge interrupt with micros() stamps.
//    They are not an oscilloscope measurement of the electrical waveform at the servo connector, and never shaft/valve motion.
// A HAL without this observer keeps the default (false): the engine then has no output evidence and applies no output judgement.
struct OutputObs {
  bool cfg_ok = false;          // the last configuration check passed (setup frequency, timer, channel routing, written duty)
  uint8_t cfg_fault = 0;        // OutputCfgFault bits of the last failed check (0 = none)
  bool armed = false;           // attached and edge counting since the attach (input buffer re-enabled)
  uint32_t armed_us = 0;        // age of the arm at the query
  uint32_t rises = 0, falls = 0;   // edges since the arm
  uint32_t last_rise_age_us = 0xFFFFFFFFu;   // age of the latest rising edge at the query (0xFFFFFFFF: none since the arm)
  uint16_t w_last_us = 0, w_min_us = 0, w_max_us = 0, period_us = 0;   // high time of the latest pulses, latest rise-to-rise
  uint16_t cmd_us = 0;          // last width written (0 detached)
  uint32_t setup_hz = 0, timer_hz = 0;   // ledcSetup() return / timer frequency read back
  uint8_t res_bits = 0, out_sel = 0, int_type = 0;
  bool out_en = false, in_en = false;
  uint32_t duty = 0;            // channel duty read back
};
enum OutputCfgFault : uint8_t { kOcSetup = 1, kOcTimer = 2, kOcRoute = 4, kOcDuty = 8, kOcInput = 16 };
// R22J195 independent cutoff evidence (pc_cutoff.h): state, alarm count and the last interrupt lateness read back from the HAL. Register and
// counter values, not a measurement at the connector.
struct CutoffObs {
  bool ready = false;
  uint8_t state = 0;            // CutoffState
  uint32_t fires = 0;           // deadlines that reached the output stage since boot
  uint32_t late_us = 0xFFFFFFFFu;   // timer counter minus deadline at the latest alarm (boot probe, then each expiry)
};
// R22J213 evidence of the latest finite reverse: register and counter values at the HAL, not a measurement at the connector or the shaft.
struct ReverseObs {
  bool ready = false;
  uint8_t state = 0;            // CutoffState
  uint32_t fires = 0;           // deadlines that reached the output stage since boot
  uint32_t late_us = 0xFFFFFFFFu;   // timer counter minus deadline at the latest alarm
  bool written = false;         // its directional write stayed on the pad
  uint32_t left_us = 0;         // effective armed interval from successful write return; qualified renewals may extend it, never past the fixed reverse end
  uint16_t completed_pulse_us = 0; // bounded trial only: same-shot natural RMT completion, not shaft evidence
  bool native_ended = false;    // this sequence actually reached its ending output in the native alarm path
};

// Normal waveform owner state: one per Actuator, outlives Engine. No allocation,
// no duplicated Engine cache. Owner task is the only writer; ISR sees integer plan only.
struct HybridDuty {
 float request=0,latched=0,residual=0;
 uint32_t anchor=0,epoch=0,index=0;
 uint16_t on_ms=0;
 int8_t dir=0;
 bool valid=false;
 void clear(){request=latched=residual=0;anchor=epoch=index=0;on_ms=0;dir=0;valid=false;}
};
struct NativePlan {
 uint32_t epoch=0,anchor_ms=0;
 uint16_t period_ms=100,on_ms=0;
 int16_t on_us=1500,neutral_us=1500;
 uint16_t lease_ms=0;
 int8_t direction=0; // caller bounds to fresh pressure/current + hard segment
#if PC_CORE_MINIMAL
 bool endpoint_retreat=false; // mark this bounded phase for effective-output observation only
#endif
 uint32_t session_ms=0; // optional ordinary owner bound; latched in native time, never renewed
 bool neutral_at_session_end=false; // renewable authorization; only for a protective-lease-qualified natural Tune end
};

enum class BoundedPublish { Refused, Preparing, Applied };
enum class TuneExpiry { Unobserved, NotExpired, NativeExpired };

class Actuator {
 public:
  virtual ~Actuator() {}
  HybridDuty hybrid; // owner-provided fixed lifetime; not ISR-owned state
  virtual void controlBegin(uint32_t) { hybrid.clear(); }
  // Same authorized operation, not a start/rearm. No output/lease/PID/cycle reset;
  // a native HAL must refuse a revoked or foreign prior owner.
  virtual bool controlHandoff(uint32_t, uint32_t) { return true; }
  virtual void controlRevoke() {}
  // Concrete HAL may order publication of STOP's new epoch and revoke against
  // its first physical route commit. The callback publishes metadata only.
  virtual void controlStop(void (*publish)(void*),void* ctx) { publish(ctx); controlRevoke(); }
  virtual void controlNeutralStop(uint32_t,int,void (*publish)(void*),void* ctx) { controlStop(publish,ctx); }
  virtual bool controlNeutralRetire(uint32_t,int) { controlRetire(); return false; }
  virtual bool controlNeutralPending() { return false; } // native configured-neutral route active
  virtual bool controlNeutralReady() { return true; } // completed carrier, safe to hand off
  // Retire this output only; preserve the same native owner and irreversible STOP revoke.
  virtual void controlRetire() { servoUs(0); }
  virtual void controlReservation(bool) {}
  virtual bool normalPublish(const NativePlan& p,uint32_t now) {
    const uint32_t phase=(now-p.anchor_ms)%p.period_ms;
    servoUs(phase<p.on_ms?p.on_us:p.neutral_us);return true;
  }
  virtual bool trackingPublish(const NativePlan& p,uint32_t now) { return normalPublish(p,now); }
  virtual BoundedPublish boundedPublish(const NativePlan& p,uint32_t now) {
    return normalPublish(p,now)?BoundedPublish::Applied:BoundedPublish::Refused;
  }
  // Ordinary Tune rectangle. Production without the native arbiter fails closed.
  virtual BoundedPublish tunePublish(const NativePlan& p,uint32_t now) {
#if PC_HOST_TEST
    return boundedPublish(p,now); // Engine-only fixtures have no T1 model
#else
    (void)p;(void)now;return BoundedPublish::Refused;
#endif
  }
  virtual bool tuneRenew(const NativePlan&,uint32_t) {
#if PC_HOST_TEST
    return true;
#else
    return false;
#endif
  }
  virtual TuneExpiry tuneExpiry(uint32_t) { return TuneExpiry::Unobserved; }
#if PC_CORE_MINIMAL
  // Positive pre-compare effective output from this expired retreat, not queued duty or other phases.
  virtual bool retreatEffective(uint32_t) { return false; }
#endif
  virtual void tuneRetire(uint32_t) { controlRetire(); }
  virtual bool tuneBackoff(int us,int8_t dir,uint32_t ms,int neutral,uint32_t) {
    return endpointBackoff(us,dir,ms,neutral);
  }
  virtual uint32_t nativeStamp(){return 0;}
  virtual bool nativeAcquisition(int8_t* dir,uint8_t* kind){(void)dir;(void)kind;return false;}
  // Main115 MG90 follow-up: the same single read of the native selection word, plus its selected width (0 when the HAL has none).
  // Observation only (pc_current_trace.h): the width is the selection, not an LEDC register readback, a pad edge or a shaft motion.
  virtual bool nativeAcquisition(int8_t* dir,uint8_t* kind,uint16_t* us){*us=0;return nativeAcquisition(dir,kind);}
  virtual bool normalSelected(int* us,uint8_t* kind) { (void)us;(void)kind;return false; }
  // us>0: 해당 펄스폭(50Hz)으로 출력, us==0: 분리(핀 LOW, LEDC 해제).  GPIO21 외 핀을 건드리지 않는다.
  virtual void servoUs(int us) = 0;
  // 하드웨어 STOP 버튼(BOOT/GPIO0 active LOW)이 눌려 있는가 (디바운스는 구현측).
  virtual bool stopButton() = 0;
  // R22E: output evidence (see OutputObs). Default: no observer.
  virtual bool outputObs(OutputObs* o) { (void)o; return false; }
  // R22J195 independent one-shot cutoff (pc_cutoff.h). A HAL without it keeps the defaults: a timed Manual start is refused and everything
  // else, ordinary Manual included, is unaffected. All of these are owner-side calls; the cutoff itself never waits for one of them.
  virtual bool cutoffReady() { return false; }
  virtual bool cutoffArm(uint32_t limit_ms, int neutral_us, uint32_t hold_ms) { (void)limit_ms; (void)neutral_us; (void)hold_ms; return false; }
  virtual bool cutoffDisarm() { return true; }     // true: nothing fired; false: the cutoff owns the output until cutoffRelease()
  virtual bool cutoffFired() { return false; }     // also true past the deadline with the interrupt still pending
  virtual void cutoffRelease() {}
  virtual bool cutoffObs(CutoffObs* o) { (void)o; return false; }
  virtual bool reverseObs(ReverseObs* o) { (void)o; return false; }
  // Main116 endpoint backoff: ONE finite write of `us` in logical direction `dir` on the native owner of `epoch`, ended by the native
  // reverse alarm `ms` after this write's own clock (the first applied edge follows inside the call), whatever the tasks do. A HAL without
  // it keeps the defaults: no backoff is ever written (the Engine records it refused) and ordinary control is unaffected.
  virtual bool endpointBackoffReady() { return false; }                               // the native deadline exists on this HAL (boot probe)
  virtual bool nativeOwned(uint32_t epoch) { (void)epoch; return false; }            // a live, unrevoked native owner of this epoch
  // Directional output with a positively live native compare, not just a
  // retained selection word. The selected value alone can outlive its IRQ.
  // The native PID plan token binds an effective current sample to one
  // publication. Only the immediate, still-leased OFF edge may follow it.
  virtual bool retireEndpointSelection(uint32_t, int8_t, uint16_t, uint32_t) { return false; }
  virtual uint32_t trackingTripCapture(uint32_t,int8_t,uint16_t) {return 0;}
  virtual bool trackingTripHandoff(uint32_t,int8_t,uint16_t,uint32_t,uint32_t) {return false;}
  virtual bool tripSelectionLive(uint32_t epoch,int8_t dir,uint16_t us) {
#if PC_HOST_TEST
    int8_t applied=0;uint8_t kind=0;uint16_t width=0;
    return nativeOwned(epoch)&&nativeAcquisition(&applied,&kind,&width)&&kind==1&&applied==dir&&width==us;
#else
    (void)epoch;(void)dir;(void)us;return false;
#endif
  }
  // Filtered escape: fixed Engine millis wall plus an optional pressure-validity lease.
  // A newer pressure sample can renew that lease but cannot extend the escape wall.
  virtual bool filteredTravelReady() { return false; } // ready for a new filtered owner, with prior RMT TX positively retired
  virtual bool endpointBackoffBounded(int, int8_t, int, uint32_t, uint32_t, uint32_t,
                                     uint32_t = 0, uint32_t = 0) { return false; }
  virtual void endpointBackoffPressure(uint32_t, uint32_t, uint32_t) {}
  virtual bool endpointBackoff(int us, int8_t dir, uint32_t ms, int neutral_us) { (void)us; (void)dir; (void)ms; (void)neutral_us; return false; }
  virtual bool endpointBackoffDue() { return true; }   // its time is over (also true past the deadline with the interrupt still pending)
  virtual void endpointBackoffEnd() {}                  // owner side: neutral selected and the deadline retired in one native step
};

struct PressureSample {     // 센서 태스크가 엔진에 푸시
  bool valid = false;       // 읽기 성공 + 보정 완료 + 유한값
  uint32_t seq = 0;         // 새 샘플마다 증가
  uint32_t t_ms = 0;        // 변환 완료 시각
  float pipe_abs_pa = 0.0f;
  float atm_abs_pa = 0.0f;  // atm_valid 일 때만 의미
  bool atm_valid = false;
};

struct CurrentSample {
  bool valid = false;       // ADC 읽기 성공 + 레일 아님
  int8_t drive_dir = 0;
  uint8_t drive_kind = 0; // 1 actual normal ON, 2 reverse ON, 0 OFF/unknown
  uint8_t provenance = 0; // 1 native read bracket coherent, 2 bracket changed/unknown
  uint16_t drive_us = 0;  // Main115 MG90 follow-up: selected width of the coherent bracket (0 none/unknown); trace observation only
  uint32_t seq = 0;
  uint32_t t_ms = 0;
  float pin_mv = 0.0f;      // 보정된 ADC 핀 전압 (esp_adc_cal 등)
  bool native_drive_live = false;  // exact effective ordinary selection on both sides of ADC
  uint32_t native_epoch = 0, native_stamp = 0, tracking_plan = 0;
  bool native_epoch_bound = false;  // runtime only: no settings or trace schema change
};

}  // namespace pc
