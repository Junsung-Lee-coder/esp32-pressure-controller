// servo_hal.h -- the servo output HAL: LEDC channel 0 on GPIO21 and its independent cutoffs. Included only by main.cpp, after its Arduino/IDF includes.
// test/servo compiles this same file over a declared register model, so the actual setup, arm, gate and retire calls run on the host.
#pragma once
#include "pc_native_duty.h"
#include "pc_filtered_endpoint.h"
#include "servo_neutral_rmt.h"
#if PC_ENDPOINT400_RMT
#include "servo_trial_rmt.h"
#endif
// Direct Arduino-ESP32 2.0.17 LEDC (channel 0 -> high-speed timer 0, 50 Hz, 16 bit) on GPIO21; NOT ESP32Servo.
// R22E output observability (pc_hal.h OutputObs), verified against the exact framework sources (references/):
//  * REGISTER evidence after every write: ledcSetup() return, timer 0 frequency/resolution, channel 0 -> timer 0 and sig_out_en,
//    GPIO21 out-select == LEDC_HS_SIG_OUT0_IDX with output enable, the written (target) duty register, the input-buffer enable.
//    The current-cycle duty (duty_rd) is not compared: a new duty takes effect at the next period boundary (IDF ledc_get_duty).
//  * PAD-INPUT evidence: ledc_channel_config() calls gpio_set_direction(OUTPUT), which disables the GPIO21 input buffer; after each
//    attach the buffer is re-enabled with gpio_hal_input_enable() (IO_MUX FUN_IE only; out-select and output enable untouched),
//    exactly as attachInterrupt() does for peripheral outputs ("FIX interrupts on peripherals outputs (eg. LEDC,...)"). The CHANGE
//    interrupt installed once at boot then counts rising/falling pad transitions with micros() stamps into fixed counters (no heap,
//    a few register reads per edge, 100 edges/s at 50 Hz). The GPIO ISR service is not IRAM-resident (ARDUINO_ISR_FLAG 0): edges are
//    deferred during flash operations, which only happen while stopped. Disarmed before every detach; never shaft/valve evidence.
// R22J195 independent Manual cutoff (pc_cutoff.h), bound to the exact Arduino-ESP32 2.0.17 / IDF 4.4.7 parts:
//  * Timer group 1 timer 0, not used by anything in this image: esp_timer owns TIMG0 LACT (esp_timer_impl_lac.c, no ISR dispatch configured),
//    the task watchdog TIMG0 WDT, the interrupt watchdog TIMG1 WDT (int_wdt.c). Arduino timerBegin() is not used: its timerAttachInterrupt
//    registers with flag 0, so the handler would be off during flash operations.
//  * timer_isr_register(ESP_INTR_FLAG_IRAM) on the setup() core: the handler stays live with the cache disabled. It is one IRAM function whose
//    whole body is force-inlined register access on DRAM data; LEDC and matrix task APIs (flash, semaphores, spinlock) are not called from it.
//  * The registers it writes are the ones those APIs write: ledc_set_duty/ledc_update_duty (duty, inc 1, num/cycle/scale 0, sig_out_en,
//    duty_start: takes effect at the next period boundary) and pinMatrixOutDetach (func_sel = SIG_GPIO_OUT_IDX).
// R22J213 per-reverse expiry: the same one-shot on timer group 1 timer 1, a second instance with its own counter, alarm, interrupt and state. The Manual deadline's
// instance is not armed, read, consumed or released by a reverse, so neither can clobber the other; each only ever writes the safe output, so their order does not matter.
template <int T> struct CutoffSocT {
  static PC_CUT_INLINE uint64_t now(bool* ok){
    auto& t=TIMERG1.hw_timer[T];t.update=1;                                  // timer_ll_get_counter_value, with a bound: a stuck latch is reported, not waited on
    uint32_t n=64;while(t.update&&--n){}
    *ok=n!=0;return ((uint64_t)t.cnt_high<<32)|t.cnt_low;
  }
  static PC_CUT_INLINE void alarmAt(uint64_t a){auto& t=TIMERG1.hw_timer[T];t.alarm_high=(uint32_t)(a>>32);t.alarm_low=(uint32_t)a;t.config.alarm_en=1;}
  static PC_CUT_INLINE void alarmOff(){TIMERG1.hw_timer[T].config.alarm_en=0;}
  static PC_CUT_INLINE void ackIrq(){TIMERG1.int_clr_timers.val=1u<<T;}       // write-only clear of this timer alone
  static PC_CUT_INLINE bool clockRunning(){auto& t=TIMERG1.hw_timer[T];return t.config.enable&&t.config.increase&&!t.config.autoreload&&t.config.divider==80;}
  static PC_CUT_INLINE bool alarmPending(uint64_t a){auto& t=TIMERG1.hw_timer[T];return t.config.alarm_en&&clockRunning()&&t.alarm_low==(uint32_t)a&&t.alarm_high==(uint32_t)(a>>32);}
  static PC_CUT_INLINE void ledcNeutral(uint32_t duty){
    auto& c=LEDC.channel_group[0].channel[0];
    c.duty.duty=duty<<4;c.conf1.duty_inc=1;c.conf1.duty_num=0;c.conf1.duty_cycle=0;c.conf1.duty_scale=0;c.conf0.sig_out_en=1;c.conf1.duty_start=1;
  }
  static PC_CUT_INLINE void padLow(){GPIO.out_w1tc=1u<<board::servo;GPIO.func_out_sel_cfg[board::servo].func_sel=SIG_GPIO_OUT_IDX;GPIO.enable_w1ts=1u<<board::servo;}
};
typedef CutoffSocT<0> CutoffSoc;
typedef CutoffSocT<1> ReverseSoc;
class Servo : public pc::Actuator {
  pc::OutputCutoff<CutoffSoc> cut_;
  int cut_neutral_=0;                                                         // the arm's neutral width: the one write a late interrupt still lets through
  static void cutoffIsr(void* arg);                                           // R22J196: defined below the class, see there
  bool cutBlocks(int us) const {return cut_.gate()&&(cut_.fired()||us!=cut_neutral_);}
  // R22J213: one finite reverse. Armed before its write, so no moment of the maximum exists without its deadline; a delay in the write shortens the pulse, never moves the end.
  pc::OutputCutoff<ReverseSoc> rev_; // boot probe for native duty and endpoint relief
  pc::NativeDuty<ReverseSoc> duty_;
  static void reverseIsr(void* arg);
#if PC_ENDPOINT400_RMT
  // One TX start per native owner. Hardware retirement is distinct from delivery
  // credit and from the Console experiment's per-boot slot in Engine.
  // All shot metadata is owned by the T1 mux, except fast revoke: it cuts the
  // pad and latches NativeDuty's atomic revoke without touching these fields.
  static constexpr uint32_t kStartMarginUs=200, kIrqMarginUs=200;
  bool shot_used_=false,shot_active_=false,shot_observe_=false,shot_irq_=false;
  std::atomic<uint32_t> shot_pad_owner_{0};
  TrialRmt::Train shot_train_;
  uint16_t shot_complete_=0;
  uint32_t shot_epoch_=0,shot_span_us_=0,shot_pressure_t_=0;
  uint64_t shot_alarm_=0,shot_end_alarm_=0,shot_wall_=0;
  static PC_CUT_INLINE bool shotMapped(){return GPIO.func_out_sel_cfg[board::servo].func_sel==TrialRmt::kSignal;}
  static PC_CUT_INLINE bool shotRouted(){return shotMapped()&&((GPIO.enable>>board::servo)&1u);}
  bool shotDormant() const {
    // After any kick, do not rewrite RMT memory or reroute merely because T1
    // fired or software cancelled. A verified natural end, unchanged stream
    // config and a positively unrouted pad retire the last hardware TX.
    return !shot_active_&&!shotMapped()&&TrialRmt::configured()&&
      (!shot_used_||TrialRmt::ended(shot_train_));
  }
  PC_CUT_INLINE void stopShot(){
    ReverseSoc::padLow(); ReverseSoc::alarmOff();
    shot_active_=false;
  }
  PC_CUT_INLINE void shotAlarm(){
    ReverseSoc::ackIrq();
    bool ok=false; const auto t=ReverseSoc::now(&ok);
    const bool owner=duty_.owned(shot_epoch_)&&!cut_.gate()&&shotRouted()&&ReverseSoc::clockRunning();
    if(ok&&owner&&t<shot_alarm_){ReverseSoc::alarmAt(shot_alarm_);return;} // stale IRQ
    shot_irq_=ok&&owner&&shot_alarm_==shot_end_alarm_&&t<=shot_wall_&&TrialRmt::ended(shot_train_);
    if(shot_irq_)shot_complete_=shot_train_.width;
    stopShot();
    // Leave metadata for reverseObs, but no stale directional selection.
    duty_.endShot();
  }
#endif
  bool attached_=false;
  uint32_t setup_hz_=0;
  std::atomic<uint8_t> cfg_fault_{0};
  std::atomic<uint16_t> cmd_us_{0};
  portMUX_TYPE mux_=portMUX_INITIALIZER_UNLOCKED;
  // Only the final first-route commit and request-time revocation share
  // this mux. STOP never waits for the publication/IRQ mux or carrier settling.
  portMUX_TYPE route_mux_=portMUX_INITIALIZER_UNLOCKED;
  // T1 mux owns configured neutral only; it never republishes a directional plan.
  bool neutral_used_=false,neutral_active_=false;
  uint32_t neutral_epoch_=0;
  uint16_t neutral_width_=0;
  static constexpr uint32_t kNeutralPeriodUs=20000,kNeutralMaxLateUs=500;
  uint64_t neutral_alarm_=0;
  static PC_CUT_INLINE bool neutralRouted(){return GPIO.func_out_sel_cfg[board::servo].func_sel==NeutralRmt::kSignal;}
  PC_CUT_INLINE void endNeutralLocked(){
    ReverseSoc::padLow();ReverseSoc::alarmOff();ReverseSoc::ackIrq();neutral_active_=false;
  }
  // Both locks held. Caller already disconnected LEDC and ended its lease.
  PC_CUT_INLINE bool startNeutralLocked(uint32_t epoch,int width,uint64_t prior=0){
    if(width<500||width>2500||!duty_.owned(epoch)||cut_.stateNow()!=pc::kCutIdle||
       GPIO.func_out_sel_cfg[board::servo].func_sel!=SIG_GPIO_OUT_IDX||!NeutralRmt::program(neutral_used_,(uint16_t)width))return false;
    bool clock_ok=false;const auto t=ReverseSoc::now(&clock_ok);
    if(!clock_ok)return false;
    // The first and later carriers use the same tested finite one-shot.
    // T1 schedules an absolute cadence; a missed/invalid renewal stays low.
    neutral_alarm_=t+kNeutralPeriodUs;
    ReverseSoc::alarmAt(neutral_alarm_);
    const auto final=ReverseSoc::now(&clock_ok);
    if(!clock_ok||final<t||final-t>=200u||(prior&&final>=prior)||!ReverseSoc::alarmPending(neutral_alarm_)||cut_.stateNow()!=pc::kCutIdle){
      ReverseSoc::alarmOff();return false;
    }
    neutral_active_=neutral_used_=true;neutral_epoch_=epoch;neutral_width_=(uint16_t)width;
    GPIO.func_out_sel_cfg[board::servo].func_sel=NeutralRmt::kSignal;
    NeutralRmt::start(); // autonomous one-shot; even a missing T1 service leaves RMT idle-low
    if(cut_.stateNow()!=pc::kCutIdle){endNeutralLocked();return false;}
    return true;
  }
  PC_CUT_INLINE void neutralAlarmLocked(){
    ReverseSoc::ackIrq();bool ok=false;const auto t=ReverseSoc::now(&ok);
    portENTER_CRITICAL_ISR(&route_mux_);
    if(!ok||!neutralRouted()||cut_.gate()||!ReverseSoc::clockRunning())endNeutralLocked();
    else if(t<neutral_alarm_){
      ReverseSoc::alarmAt(neutral_alarm_);
      if(!ReverseSoc::alarmPending(neutral_alarm_))endNeutralLocked();
    }
    else if(t-neutral_alarm_>kNeutralMaxLateUs||!NeutralRmt::program(true,neutral_width_))endNeutralLocked();
    else {
      neutral_alarm_+=kNeutralPeriodUs;
      ReverseSoc::alarmAt(neutral_alarm_);
      if(!ReverseSoc::alarmPending(neutral_alarm_)||cut_.gate())endNeutralLocked();
      else NeutralRmt::start(); // no matrix write or chance to revive a revoked owner
    }
    portEXIT_CRITICAL_ISR(&route_mux_);
  }
  bool retreatOwnsLocked() const {
#if PC_ENDPOINT400_RMT
    if(shot_active_)return true;
#endif
    return duty_.neutralRetreatOwns();
  }
  bool takeNeutralLocked(uint32_t epoch,int width){
    if(neutral_active_&&neutralRouted())return neutral_epoch_==epoch&&duty_.owned(epoch);
    if(!duty_.owned(epoch)||retreatOwnsLocked())return false;
    const uint64_t prior=rev_.ready()&&cut_.stateNow()==pc::kCutIdle&&
      GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX?duty_.neutralRetireDeadline():0;
    if(neutral_active_)endNeutralLocked();
    retireRectangleLocked(epoch);
    return prior&&startNeutralLocked(epoch,width,prior);
  }
  static uint32_t widthDuty(uint16_t us){return (uint32_t(us)*65536u/20000u)<<4;}
  static bool routeFirst(void* raw,uint32_t epoch,uint64_t alarm){
    auto& s=*static_cast<Servo*>(raw);
    portENTER_CRITICAL(&s.route_mux_);
    const auto& c=LEDC.channel_group[0].channel[0];
    // IDF's ledc_get_duty reads duty_rd. Checking only duty (the next-frame
    // target) would permit an old directional high in the current frame.
    const bool from_neutral=s.neutral_active_&&neutralRouted();
    const bool ready=s.duty_.firstRouteEligible(epoch)&&s.cut_.stateNow()==pc::kCutIdle&&
      (from_neutral?NeutralRmt::complete():GPIO.func_out_sel_cfg[board::servo].func_sel==SIG_GPIO_OUT_IDX)&&
      ((GPIO.enable>>board::servo)&1u)&&!((GPIO.out>>board::servo)&1u)&&
      !c.duty_rd.duty_read&&!c.duty.duty&&c.conf0.sig_out_en;
    bool clock_ok=false; const uint64_t t=ReverseSoc::now(&clock_ok);
    // Allow only the short, interrupt-masked readback + matrix store here.
    // Refuse a near-due alarm, not just an already pending interrupt.
    const bool ok=ready&&clock_ok&&alarm>t&&alarm-t>50u&&ReverseSoc::alarmPending(alarm);
    if(ok){
      // Atomic owner swap with STOP. NativeDuty already armed and verified
      // the directional deadline on T1; never disable that compare here.
      GPIO.func_out_sel_cfg[board::servo].func_sel=LEDC_HS_SIG_OUT0_IDX;
      s.neutral_active_=false;
    }
    portEXIT_CRITICAL(&s.route_mux_);
    return ok;
  }
  bool armed_=false,have_rise_=false;uint8_t last_lvl_=0;
  uint32_t arm_t_=0,rises_=0,falls_=0,t_rise_=0;uint16_t w_last_=0,w_min_=0,w_max_=0,period_=0;
#if PC_CORE_MINIMAL
  // Owned by mux_. One fresh positively attributed rising edge per native retreat rectangle.
  uint32_t retreat_epoch_=0,retreat_stamp_=0;
  uint16_t retreat_us_=0;
  int8_t retreat_dir_=0;
  bool retreat_effective_=false;
#endif
  bool tripSelectionLiveLocked(uint32_t epoch,int8_t dir,uint16_t us) {
    const auto& timer=TIMERG1.hw_timer[1];
    const uint64_t next=(uint64_t(timer.alarm_high)<<32)|timer.alarm_low;
    const auto& channel=LEDC.channel_group[0].channel[0];
    return cut_.stateNow()==pc::kCutIdle&&GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX&&
      ((GPIO.enable>>board::servo)&1u)&&channel.conf0.sig_out_en&&channel.duty_rd.duty_read==widthDuty(us)&&
      duty_.tripSelectionLive(epoch,dir,us,next);
  }
  static void edgeIsr(void* arg){static_cast<Servo*>(arg)->onEdge();}
  void onEdge(){
    const uint32_t t=(uint32_t)micros();
    const uint8_t lvl=(uint8_t)((GPIO.in>>board::servo)&1u);
    portENTER_CRITICAL_ISR(&mux_);
    if(armed_){
      if(lvl&&!last_lvl_){
#if PC_CORE_MINIMAL
        // Ignore old ISR entries, queued-only duty and late edges at/past the actual compare.
        if(retreat_us_&&!retreat_effective_&&(int32_t)(t-arm_t_)>=0&&duty_.stamp()==retreat_stamp_&&
           ((GPIO.in>>board::servo)&1u)&&(REG_READ(GPIO_PIN_MUX_REG[board::servo])&FUN_IE)&&
           tripSelectionLiveLocked(retreat_epoch_,retreat_dir_,retreat_us_))retreat_effective_=true;
#endif
        if(have_rise_){const uint32_t p=t-t_rise_;period_=(uint16_t)(p>0xFFFFu?0xFFFFu:p);}t_rise_=t;have_rise_=true;++rises_;
      }
      else if(!lvl&&last_lvl_&&have_rise_){const uint32_t w=t-t_rise_;const uint16_t ww=(uint16_t)(w>0xFFFFu?0xFFFFu:w);w_last_=ww;if(!falls_||ww<w_min_)w_min_=ww;if(ww>w_max_)w_max_=ww;++falls_;}
    }
    last_lvl_=lvl;
    portEXIT_CRITICAL_ISR(&mux_);
  }
  uint8_t check(uint32_t duty) const {
    uint8_t f=0;
    // the same register fields ledc_ll_get_channel_timer()/ledc_ll_get_duty_resolution() read (hal/ledc_ll.h is C-only: its inline
    // helpers convert unsigned int to enums implicitly, which C++ rejects -- R22E native attempt 1)
    const uint32_t tsel=LEDC.channel_group[0].channel[0].conf0.timer_sel,res=LEDC.timer_group[0].timer[0].conf.duty_resolution;
    if(tsel!=0||!setup_hz_||ledc_get_freq(LEDC_HIGH_SPEED_MODE,LEDC_TIMER_0)!=setup_hz_||res!=16)f|=pc::kOcTimer;
    if(GPIO.func_out_sel_cfg[board::servo].func_sel!=LEDC_HS_SIG_OUT0_IDX||!((GPIO.enable>>board::servo)&1u)||!LEDC.channel_group[0].channel[0].conf0.sig_out_en)f|=pc::kOcRoute;
    if((LEDC.channel_group[0].channel[0].duty.duty>>4)!=duty)f|=pc::kOcDuty;
    if(!(REG_READ(GPIO_PIN_MUX_REG[board::servo])&FUN_IE))f|=pc::kOcInput;
    return f;
  }
 public:
  void begin(){
    pinMode(board::servo,OUTPUT);digitalWrite(board::servo,LOW);
#if PC_ENDPOINT400_RMT
    TrialRmt::begin();
#endif
    NeutralRmt::begin();
    setup_hz_=ledcSetup(0,50,16);                     // R22E: the returned frequency is evidence; 0 = setup failure (drives refused)
    if(!setup_hz_)cfg_fault_.store(pc::kOcSetup);
    attachInterruptArg(board::servo,edgeIsr,this,CHANGE);   // once; counted only while armed (attached)
    pinMode(board::stop,INPUT_PULLUP);
    // R22J195: once at boot, on this core. A failure of any step leaves cutoffReady() false: a timed Manual is refused, ordinary Manual is unaffected.
    timer_config_t tc={};tc.divider=80;tc.counter_dir=TIMER_COUNT_UP;tc.counter_en=TIMER_PAUSE;tc.alarm_en=TIMER_ALARM_DIS;tc.auto_reload=TIMER_AUTORELOAD_DIS;tc.intr_type=TIMER_INTR_LEVEL;
    bool ok=timer_init(TIMER_GROUP_1,TIMER_0,&tc)==ESP_OK&&timer_set_counter_value(TIMER_GROUP_1,TIMER_0,0)==ESP_OK&&timer_enable_intr(TIMER_GROUP_1,TIMER_0)==ESP_OK&&
            timer_isr_register(TIMER_GROUP_1,TIMER_0,cutoffIsr,this,ESP_INTR_FLAG_IRAM|ESP_INTR_FLAG_LEVEL2|ESP_INTR_FLAG_LEVEL3,nullptr)==ESP_OK&&timer_start(TIMER_GROUP_1,TIMER_0)==ESP_OK;
    if(ok){ok=cut_.probeStart(2000);if(ok){delay(5);ok=cut_.probeDone();}}   // the real interrupt route answered, with no output register touched
    cut_.setReady(ok);
    if(!ok)Serial.print("{\"warn\":\"cutoff_unavailable\"}\n");
    // R22J213: the same steps for the reverse timer, separately: its failure refuses only the reversal; ordinary control and the Manual limit do not depend on it.
    bool rok=timer_init(TIMER_GROUP_1,TIMER_1,&tc)==ESP_OK&&timer_set_counter_value(TIMER_GROUP_1,TIMER_1,0)==ESP_OK&&timer_enable_intr(TIMER_GROUP_1,TIMER_1)==ESP_OK&&
             timer_isr_register(TIMER_GROUP_1,TIMER_1,reverseIsr,this,ESP_INTR_FLAG_IRAM|ESP_INTR_FLAG_LEVEL2|ESP_INTR_FLAG_LEVEL3,nullptr)==ESP_OK&&timer_start(TIMER_GROUP_1,TIMER_1)==ESP_OK;
    if(rok){rok=rev_.probeStart(2000);if(rok){delay(5);rok=rev_.probeDone();}}
    rev_.setReady(rok);
    if(!rok)Serial.print("{\"warn\":\"reverse_cutoff_unavailable\"}\n");
  }
  bool nativeReady() const {return setup_hz_&&cut_.ready()&&rev_.ready();}
  void controlBegin(uint32_t epoch) override {
    portENTER_CRITICAL(&mux_);
#if PC_CORE_MINIMAL
    retreat_us_=0;retreat_effective_=false;
#endif
#if PC_ENDPOINT400_RMT
    if(shot_active_)stopShot();
    shot_observe_=false;shot_pad_owner_.store(0,std::memory_order_seq_cst);
#endif
    if(neutral_active_&&!neutralRouted())endNeutralLocked();
    duty_.begin(epoch,neutral_active_);if(GPIO.func_out_sel_cfg[board::servo].func_sel!=LEDC_HS_SIG_OUT0_IDX)attached_=false;portEXIT_CRITICAL(&mux_);hybrid.clear();
  }
  void controlRevoke() override {
    portENTER_CRITICAL(&route_mux_);duty_.revoke();portEXIT_CRITICAL(&route_mux_);
  }
  void controlStop(void (*publish)(void*),void* ctx) override {
    portENTER_CRITICAL(&route_mux_);
    publish(ctx);duty_.revoke();  // no counter-to-pad-cut gap visible to routeFirst
    portEXIT_CRITICAL(&route_mux_);
  }
  void controlNeutralStop(uint32_t epoch,int neutral,void (*publish)(void*),void* ctx) override {
    portENTER_CRITICAL(&mux_);portENTER_CRITICAL(&route_mux_);
    publish(ctx);
    if(takeNeutralLocked(epoch,neutral))duty_.close(); // do not disconnect our committed neutral route
    else if(!(neutral_active_&&neutralRouted()))duty_.revoke();
    // A duplicate ordinary Stop must not truncate an already committed neutral frame.
    else duty_.close();
    portEXIT_CRITICAL(&route_mux_);portEXIT_CRITICAL(&mux_);
  }
  bool controlNeutralRetire(uint32_t epoch,int neutral) override {
    portENTER_CRITICAL(&mux_);portENTER_CRITICAL(&route_mux_);
    const bool ok=takeNeutralLocked(epoch,neutral);
    portEXIT_CRITICAL(&route_mux_);portEXIT_CRITICAL(&mux_);return ok;
  }
  bool controlNeutralPending() override {
    portENTER_CRITICAL(&mux_);const bool on=neutral_active_&&neutralRouted();portEXIT_CRITICAL(&mux_);return on;
  }
  bool controlNeutralReady() override {
    portENTER_CRITICAL(&mux_);
    const bool ready=!neutralRouted()||(neutral_active_&&NeutralRmt::complete());
    portEXIT_CRITICAL(&mux_);return ready;
  }
  void controlRetire() override {
    portENTER_CRITICAL(&mux_);
    if(neutral_active_)endNeutralLocked();
#if PC_ENDPOINT400_RMT
    if(shot_active_)stopShot();
#endif
    duty_.retire();portEXIT_CRITICAL(&mux_);
  }
  bool controlHandoff(uint32_t from,uint32_t to) override {
    portENTER_CRITICAL(&mux_);const bool ok=!cut_.gate()&&duty_.handoff(from,to);portEXIT_CRITICAL(&mux_);
    if(cut_.gate()){duty_.revoke();cut_.enforce();return false;}
    return ok;
  }
  void controlReservation(bool on) override {duty_.reserve(on);}
  // Arduino millis()/micros() share the esp_timer clock. Read T1 first,
  // while holding mux_, so clock translation cannot add the intervening time.
  static uint64_t elapsedUsSince(uint32_t started) {
    // The low 32 us bits wrap independently of millis. Keep only the
    // sub-ms residue of one coherent ms bracket, including across wrap.
    const uint32_t before=millis(), us=(uint32_t)micros(), after=millis();
    if(after-before>1u)return UINT64_MAX;
    const uint32_t ms=us-before*1000u<1000u?before:after, tail=us-ms*1000u;
    if(tail>=1000u)return UINT64_MAX;
    return (uint64_t)(ms-started)*1000u+tail;
  }
  pc::BoundedPublish publishGuarded(const pc::NativePlan& p,uint32_t now,bool tracking) {
    using Result=pc::BoundedPublish;
    if(!rev_.ready()||(!tracking&&!p.session_ms)||!p.lease_ms)return Result::Refused;
    portENTER_CRITICAL(&mux_);
    const bool from_neutral=neutral_active_&&neutralRouted();
    if(neutral_active_&&!from_neutral)endNeutralLocked();
    if(from_neutral){
      if(!duty_.canPublish(p)||cut_.gate()||!p.period_ms||!p.on_ms||p.on_ms>p.period_ms||p.lease_ms>1000||
         p.on_us<500||p.on_us>2500||p.neutral_us<500||p.neutral_us>2500||p.on_us==p.neutral_us||
         (p.direction!=1&&p.direction!=-1)||duty_.boundedSessionStarted()){
        portEXIT_CRITICAL(&mux_);return Result::Refused;
      }
    }
    bool ok=false,preparing=false,attempted=false;
    const bool routed=GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX;
    const bool first=tracking?!routed:!duty_.boundedSessionStarted();
    if(duty_.canPublish(p)&&cut_.stateNow()==pc::kCutIdle&&(first||routed)){
      if(first){
        // Do not call ledcAttachPin: IDF seeds it from the old effective
        // duty and routes the channel as part of that call. Stage zero
        // while physically detached; never wait a carrier frame on a lease.
        if(!from_neutral)ReverseSoc::padLow();
        attached_=false;armed_=false;
        const auto& c=LEDC.channel_group[0].channel[0];
        if(c.duty.duty||!c.conf0.sig_out_en)ReverseSoc::ledcNeutral(0);
        gpio_hal_context_t h;h.dev=GPIO_LL_GET_HW(GPIO_PORT_0);gpio_hal_input_enable(&h,(gpio_num_t)board::servo);
      }
      bool clock_ok=false;const uint64_t t=ReverseSoc::now(&clock_ok),elapsed=elapsedUsSince(now);
      const uint32_t lease=(uint32_t)p.lease_ms*1000u,session=(uint32_t)p.session_ms*1000u;
      if(clock_ok&&elapsed<lease&&(tracking||elapsed<session)&&duty_.canPublish(p)){
        const uint32_t at=tracking?now+(uint32_t)(elapsed/1000u):now;
        const uint32_t session_left=tracking?0u:session-(uint32_t)elapsed;
        const auto& c=LEDC.channel_group[0].channel[0];
        if(first&&LEDC.timer_group[0].timer[0].conf.duty_resolution==16&&setup_hz_&&c.conf0.timer_sel==0&&
            (REG_READ(GPIO_PIN_MUX_REG[board::servo])&FUN_IE)){
          preparing=c.duty_rd.duty_read!=0||c.duty.duty!=0;
          if(from_neutral){
            const uint32_t age=at-p.anchor_ms;
            if(age>p.period_ms+1000u){portEXIT_CRITICAL(&mux_);return Result::Refused;}
            if(!NeutralRmt::complete()||!duty_.firstRouteEligible(p.epoch)||
               neutral_alarm_<=t||neutral_alarm_-t<=kNeutralMaxLateUs)preparing=true;
          }
          if(tracking&&((at-p.anchor_ms)>=p.period_ms||((at-p.anchor_ms)%p.period_ms)>=p.on_ms)){
            // No stale fractional cycle or neutral-only plan can first route the pad.
            // Continuous commands may use a later cycle under a fresh bounded lease.
            preparing=(p.on_ms==p.period_ms)?preparing:true;
          }
          if(!preparing){attempted=true;ok=duty_.publish(p,at,false,t,lease-elapsed,session_left,routeFirst,this,from_neutral);}
        }else if(!first)ok=duty_.publish(p,at,cut_.gate(),t,lease-elapsed,session_left);
      }
      if(ok&&first){
#if PC_CORE_MINIMAL
        retreat_us_=!tracking&&p.endpoint_retreat&&p.on_us!=p.neutral_us?(uint16_t)p.on_us:0;
        retreat_epoch_=p.epoch;retreat_dir_=p.direction;retreat_stamp_=duty_.stamp();retreat_effective_=false;
#endif
        attached_=true;armed_=true;arm_t_=(uint32_t)micros();rises_=falls_=0;have_rise_=false;w_last_=w_min_=w_max_=period_=0;
        last_lvl_=(uint8_t)((GPIO.in>>board::servo)&1u);
      }
    }
    if(!ok&&from_neutral&&neutral_active_){
      if(attempted){
        // The final gate refused before the swap. Discard the staged session
        // and restore its original neutral cadence, not a new owner/epoch.
        duty_.resetSession();
        portENTER_CRITICAL(&route_mux_);
        if(neutralRouted()&&!cut_.gate()){
          bool clock_ok=false;const auto t=ReverseSoc::now(&clock_ok);
          if(clock_ok&&t<neutral_alarm_){ReverseSoc::alarmAt(neutral_alarm_);
            if(!ReverseSoc::alarmPending(neutral_alarm_))endNeutralLocked();}
          else endNeutralLocked();
        }else endNeutralLocked();
        portEXIT_CRITICAL(&route_mux_);
      }
    }else if(!ok&&!preparing)duty_.retire();
    portEXIT_CRITICAL(&mux_);
    if(cut_.gate()){controlRevoke();cut_.enforce();ok=preparing=false;}
    int selected=0;uint8_t kind=0;duty_.selected(&selected,&kind);cmd_us_.store((uint16_t)selected);
    // The old servoUs attach also refreshed observation. Do it outside both
    // muxes: the SDK's frequency read takes its own lock, and T1 must stay live.
    if(ok&&first&&selected)cfg_fault_.store(check((uint32_t)selected*65536u/20000u));
    return ok?Result::Applied:preparing?Result::Preparing:Result::Refused;
  }
  pc::BoundedPublish boundedPublish(const pc::NativePlan& p,uint32_t now) override {return publishGuarded(p,now,false);}
  bool trackingPublish(const pc::NativePlan& p,uint32_t now) override {
    return publishGuarded(p,now,true)==pc::BoundedPublish::Applied;
  }
  pc::BoundedPublish tunePublish(const pc::NativePlan& p,uint32_t now) override {return boundedPublish(p,now);}
  bool tuneRenew(const pc::NativePlan& p,uint32_t now) override {
    portENTER_CRITICAL(&mux_);
    bool clock_ok=false;const auto t=ReverseSoc::now(&clock_ok), age=elapsedUsSince(now);
    const uint32_t span=(uint32_t)p.lease_ms*1000u;
    const bool ok=clock_ok&&age<span&&cut_.stateNow()==pc::kCutIdle&&
      GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX&&duty_.renewTune(p,t,span-age);
    if(!ok&&duty_.owned(p.epoch)&&cut_.stateNow()==pc::kCutIdle)duty_.tuneCut();
    portEXIT_CRITICAL(&mux_);
    if(cut_.gate()){cut_.enforce();return false;}
    return ok;
  }
  pc::TuneExpiry tuneExpiry(uint32_t epoch) override {
    portENTER_CRITICAL(&mux_);const bool expired=duty_.tuneExpired(epoch);portEXIT_CRITICAL(&mux_);
    return expired?pc::TuneExpiry::NativeExpired:pc::TuneExpiry::NotExpired;
  }
#if PC_CORE_MINIMAL
  bool retreatEffective(uint32_t epoch) override {
    portENTER_CRITICAL(&mux_);
    // T1 expiry clears the selection and increments its stamp once. Renewals
    // do not touch it; any other selected-plan change invalidates the witness.
    const bool ok=retreat_us_&&retreat_effective_&&epoch==retreat_epoch_&&duty_.tuneExpired(epoch)&&
      duty_.stamp()==retreat_stamp_+1u;
    portEXIT_CRITICAL(&mux_);return ok;
  }
#endif
  bool retireEndpointSelection(uint32_t epoch,int8_t dir,uint16_t us,uint32_t stamp) override {
    portENTER_CRITICAL(&mux_);
    const bool live=duty_.stamp()==stamp&&tripSelectionLiveLocked(epoch,dir,us);
    if(live) retireRectangleLocked(epoch);
    const bool ok=live&&duty_.owned(epoch)&&cut_.stateNow()==pc::kCutIdle;
    portEXIT_CRITICAL(&mux_);
    return ok;
  }
  void tuneRetire(uint32_t epoch) override {
    portENTER_CRITICAL(&mux_);
    if(duty_.owned(epoch)&&cut_.stateNow()==pc::kCutIdle){
      if(neutral_active_&&neutralRouted())duty_.resetSession();
      else retireRectangleLocked(epoch);
    }
    portEXIT_CRITICAL(&mux_);
  }
 private:
  void retireRectangleLocked(uint32_t epoch) {
      duty_.tuneRetire(epoch);
      // Stage zero while detached, so the next independently qualified
      // rectangle need not wait out an old effective width at its launch.
      ReverseSoc::ledcNeutral(0);attached_=armed_=false;cmd_us_.store(0);
#if PC_CORE_MINIMAL
      retreat_us_=0;retreat_effective_=false;
#endif
  }
 public:
  bool normalPublish(const pc::NativePlan& p,uint32_t now) override {
    // Share the exact zero-duty staging and route_mux_-serialized routeFirst/revoke
    // path of publishGuarded(); never call ledcAttachPin outside route_mux_.
    return publishGuarded(p,now,!p.session_ms)==pc::BoundedPublish::Applied;
  }
  uint32_t nativeStamp() override{return duty_.stamp();}
  bool nativeAcquisition(int8_t* dir,uint8_t* kind) override {
    uint16_t us=0;return nativeAcquisition(dir,kind,&us);
  }
  bool nativeAcquisition(int8_t* dir,uint8_t* kind,uint16_t* us) override {
#if PC_CORE_MINIMAL
    // The selection word is the queued command, not the carrier's effective
    // duty. Never attach its direction to an ADC sample before the latch.
    *dir=0;*kind=0;*us=0;
    portENTER_CRITICAL(&mux_);
    const auto route=GPIO.func_out_sel_cfg[board::servo].func_sel;
    const uint32_t bit=1u<<board::servo;
    const auto& channel=LEDC.channel_group[0].channel[0];
    const uint32_t effective=channel.duty_rd.duty_read;
    bool ok=false;
    if(GPIO.enable&bit){
      if(route==SIG_GPIO_OUT_IDX)ok=!(GPIO.out&bit); // positively detached
      else if(route==NeutralRmt::kSignal&&neutral_active_&&!cut_.gate())ok=true; // known neutral-only, never directional evidence
      else if(route==LEDC_HS_SIG_OUT0_IDX&&channel.conf0.sig_out_en&&!cut_.gate()){
        if(!effective)ok=true; // routed but still carrying zero duty
        else{
          int8_t d=0;uint8_t k=0;uint16_t width=0;
          if(duty_.acquisition(&d,&k,&width)&&effective==widthDuty(width)){
            if((k==1||k==2)&&(d==1||d==-1)){*dir=d;*kind=k;*us=width;ok=true;}
            else if(k==0&&d==0)ok=true; // known neutral, not direction evidence
          }
        }
      }
    }
    portEXIT_CRITICAL(&mux_);
    return ok;
#else
    if(cut_.gate()){*dir=0;*kind=0;*us=0;return true;}
    return duty_.acquisition(dir,kind,us);
#endif
  }
  bool normalSelected(int* us,uint8_t* kind) override {
    if(!duty_.live())return false;
    duty_.selected(us,kind);if(cut_.gate()){*us=0;*kind=0;}return true;
  }
  void servoUs(int us) override {
    if(us==0){
      portENTER_CRITICAL(&mux_);armed_=false;if(neutral_active_)endNeutralLocked();portEXIT_CRITICAL(&mux_);   // the input-buffer disable of the detach is not an edge
      if(attached_)ledcDetachPin(board::servo);attached_=false;pinMode(board::servo,OUTPUT);digitalWrite(board::servo,LOW);cmd_us_.store(0);return;}
#if PC_ENDPOINT400_RMT
    // requestStop() tries a legacy neutral after its immediate native revoke.
    // Once the trial takes the pin, do not reattach LEDC even at neutral.
    if(shot_pad_owner_.load(std::memory_order_seq_cst))return;
#endif
    if(neutralRouted()||cutBlocks(us))return;
    if(!attached_){
      ledcWrite(0,0);ledcAttachPin(board::servo,0);attached_=true;
      gpio_hal_context_t h;h.dev=GPIO_LL_GET_HW(GPIO_PORT_0);gpio_hal_input_enable(&h,(gpio_num_t)board::servo);
      portENTER_CRITICAL(&mux_);armed_=true;arm_t_=(uint32_t)micros();rises_=falls_=0;have_rise_=false;w_last_=w_min_=w_max_=period_=0;
      last_lvl_=(uint8_t)((GPIO.in>>board::servo)&1u);portEXIT_CRITICAL(&mux_);
    }
    us=constrain(us,500,2500);
    const uint32_t duty=(uint32_t)us*65536u/20000u;
    ledcWrite(0,duty);cmd_us_.store((uint16_t)us);
    if(cutBlocks(us)){cut_.enforce();return;}                                 // R22J195 the alarm raced this write: the pad is cut now; not an output fault
    cfg_fault_.store((uint8_t)((setup_hz_?0:pc::kOcSetup)|check(duty)));
  }
  bool cutoffReady() override {return cut_.ready();}
  bool cutoffArm(uint32_t limit_ms,int neutral_us,uint32_t hold_ms) override {
    const int n=constrain(neutral_us,500,2500);                               // the width servoUs() would write
    cut_neutral_=n;return cut_.arm(limit_ms,(uint32_t)n*65536u/20000u,hold_ms);
  }
  bool cutoffDisarm() override {return cut_.disarm();}
  bool cutoffFired() override {return cut_.gate();}
  void cutoffRelease() override {cut_.release();}
  bool cutoffObs(pc::CutoffObs* o) override {if(!o)return false;o->ready=cut_.ready();o->state=(uint8_t)cut_.stateNow();o->fires=cut_.fires();o->late_us=cut_.lateUs();return true;}
  bool reverseObs(pc::ReverseObs* o) override {
    if(!o)return false;o->ready=rev_.ready();
    if(duty_.live()){
      portENTER_CRITICAL(&mux_);
#if PC_ENDPOINT400_RMT
      if(shot_observe_){
        o->written=shot_used_; o->native_ended=shot_irq_; o->completed_pulse_us=shot_complete_; o->left_us=shot_span_us_;
        o->state=shot_active_?pc::kCutArmed:shot_irq_?pc::kCutDetached:pc::kCutIdle;
        portEXIT_CRITICAL(&mux_);return true;
      }
#endif
      const bool ok=duty_.reverseObservation(o);portEXIT_CRITICAL(&mux_);return ok;
    }
    return false;
  }
  // Main116 endpoint backoff, on the native owner only: NativeDuty::backoff selects the width and the reverse timer's alarm (timer group 1
  // timer 1, the reverseIsr below) ends it at neutral ms after the write's own clock, with no task involved. The reverse timer's boot probe
  // must have answered (rev_.ready(), as for every native publication). An unrouted pad is attached at neutral first: no directional write
  // exists before its deadline. A Manual deadline that fired, or fires inside the write (cut_.gate()), cuts the pad: nothing is written.
  bool endpointBackoffReady() override {return rev_.ready();}
  bool nativeOwned(uint32_t epoch) override {portENTER_CRITICAL(&mux_);const bool ok=duty_.owned(epoch);portEXIT_CRITICAL(&mux_);return ok;}
  uint32_t trackingTripCapture(uint32_t epoch,int8_t dir,uint16_t us) override {
    portENTER_CRITICAL(&mux_);
    const auto& timer=TIMERG1.hw_timer[1];const uint64_t next=(uint64_t(timer.alarm_high)<<32)|timer.alarm_low;
    const auto& c=LEDC.channel_group[0].channel[0];
    const bool routed=cut_.stateNow()==pc::kCutIdle&&GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX&&
      ((GPIO.enable>>board::servo)&1u)&&c.conf0.sig_out_en;
    const uint32_t plan=routed&&c.duty_rd.duty_read==widthDuty(us)?duty_.trackingTripCapture(epoch,dir,us,next):0;
    portEXIT_CRITICAL(&mux_);
    return plan;
  }
  bool trackingTripHandoff(uint32_t epoch,int8_t dir,uint16_t us,uint32_t stamp,uint32_t plan) override {
    portENTER_CRITICAL(&mux_);
    const auto& timer=TIMERG1.hw_timer[1];const uint64_t next=(uint64_t(timer.alarm_high)<<32)|timer.alarm_low;
    const auto& c=LEDC.channel_group[0].channel[0];
    const bool routed=cut_.stateNow()==pc::kCutIdle&&GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX&&
      ((GPIO.enable>>board::servo)&1u)&&c.conf0.sig_out_en;
    int selected=0;uint8_t kind=0;duty_.selected(&selected,&kind);
    const uint32_t effective=c.duty_rd.duty_read,hit=widthDuty(us),neutral=widthDuty((uint16_t)selected);
    // The old forward width can still be effective for the rest of its
    // carrier frame. In either safe case the caller must detach and stage
    // zero; this proof never permits a direct directional matrix switch.
    const bool neutral_safe=kind==0&&selected>0&&c.duty.duty==neutral&&(effective==neutral||effective==hit);
    const bool ok=routed&&duty_.trackingTripHandoff(epoch,dir,us,stamp,plan,next,effective==hit,neutral_safe);
    portEXIT_CRITICAL(&mux_);
    return ok;
  }
  bool tripSelectionLive(uint32_t epoch,int8_t dir,uint16_t us) override {
    portENTER_CRITICAL(&mux_);
    const bool ok=tripSelectionLiveLocked(epoch,dir,us);
    portEXIT_CRITICAL(&mux_);
    return ok;
  }
  bool tuneBackoff(int us,int8_t dir,uint32_t ms,int neutral,uint32_t epoch) override {
    // Only transfer from this still-live routed Tune selection. Never use the
    // legacy LEDC attach after a missed Tune lease. The reverse itself owns
    // its configured deadline, not the ordinary leg's current lease.
    if(!rev_.ready())return false;
    portENTER_CRITICAL(&mux_);
    const bool ok=cut_.stateNow()==pc::kCutIdle&&GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX&&
      duty_.tuneDriveLive(epoch)&&duty_.backoff(us,dir,ms,neutral,false,true);
    portEXIT_CRITICAL(&mux_);
    if(cut_.gate()){duty_.revoke();cut_.enforce();return false;}
    return ok;
  }
  bool endpointBackoff(int us,int8_t dir,uint32_t ms,int neutral_us) override {
    if(!rev_.ready()||!duty_.live())return false;
    us=constrain(us,500,2500);const int n=constrain(neutral_us,500,2500);
    if(GPIO.func_out_sel_cfg[board::servo].func_sel!=LEDC_HS_SIG_OUT0_IDX)attached_=false;
    if(!attached_)servoUs(n);                                                   // neutral only
    portENTER_CRITICAL(&mux_);bool ok=duty_.backoff((uint32_t)us,dir,ms,(uint32_t)n,cut_.gate());portEXIT_CRITICAL(&mux_);
    if(cut_.gate()){duty_.revoke();cut_.enforce();ok=false;}                    // T0 may have fired during the write
    if(!ok){portENTER_CRITICAL(&mux_);duty_.retireReverse(cut_.gate());portEXIT_CRITICAL(&mux_);}
    int selected=0;uint8_t kind=0;duty_.selected(&selected,&kind);cmd_us_.store((uint16_t)selected);
    return ok;
  }
#if PC_ENDPOINT400_RMT
  bool filteredTravelReady() override {
    portENTER_CRITICAL(&mux_);
    const bool ok=rev_.ready()&&ReverseSoc::clockRunning()&&shotDormant();
    portEXIT_CRITICAL(&mux_);
    return ok;
  }
  bool endpointBackoffBounded(int us,int8_t dir,int neutral,uint32_t epoch,uint32_t detected,uint32_t admit_ms,
                              uint32_t pressure_t=0,uint32_t pressure_ms=0) override {
    if(!rev_.ready()||!admit_ms||admit_ms>pc::kEscMsMax||us<500||us>2500||us==neutral||(dir!=1&&dir!=-1))return false;
    portENTER_CRITICAL(&mux_);
    bool ok=false;
    if(!shot_observe_&&duty_.owned(epoch)&&!cut_.gate()&&shotDormant()){
      shot_used_=false; // positively retired; an attempted program without a kick creates no new TX
      // Retire the ordinary LEDC selection first. No LEDC route or reverse
      // register write can appear again in this shot. STOP always cuts matrix.
      shot_pad_owner_.store(1,std::memory_order_seq_cst);
      duty_.retire(); attached_=false; armed_=false;
      bool clock_ok=false;
      const uint64_t t=ReverseSoc::now(&clock_ok), elapsed=elapsedUsSince(detected);
      const uint64_t pressure_age=pressure_ms?elapsedUsSince(pressure_t):0;
      const uint32_t bound=admit_ms*1000u, margin=kStartMarginUs+kIrqMarginUs;
      if(clock_ok&&elapsed+us+2*TrialRmt::kLowUs+margin<bound&&
         (!pressure_ms||pressure_age+us+2*TrialRmt::kLowUs+margin<(uint64_t)pressure_ms*1000u)){
        shot_wall_=t+bound-elapsed; // earlier of detection+configured duration or original travel wall
        shot_end_alarm_=shot_wall_-kIrqMarginUs;
        shot_alarm_=shot_end_alarm_;
        if(pressure_ms){const uint64_t p=t+(uint64_t)pressure_ms*1000u-pressure_age;if(p<shot_alarm_)shot_alarm_=p;}
        const uint32_t waveform=(uint32_t)(shot_end_alarm_-t-kStartMarginUs);
        const auto train=TrialRmt::fit((uint16_t)us,waveform);
        if(TrialRmt::program(train)){
          ReverseSoc::alarmAt(shot_alarm_);
          // Serialize the only route/start with request-time STOP and reread
          // native time after acquiring that lock.
          portENTER_CRITICAL(&route_mux_);
          const uint64_t final=ReverseSoc::now(&clock_ok);
          if(clock_ok&&final>=t&&TrialRmt::startReady()&&final<shot_end_alarm_-waveform-50u&&
              final+us+2*TrialRmt::kLowUs<shot_alarm_&&ReverseSoc::alarmPending(shot_alarm_)&&
              !cut_.gate()&&!shotMapped()&&duty_.noteShot(epoch,(uint16_t)us,dir)){
            shot_epoch_=epoch; shot_train_=train; shot_complete_=0; shot_irq_=false; shot_pressure_t_=pressure_t;
            shot_used_=shot_active_=shot_observe_=true;
            GPIO.func_out_sel_cfg[board::servo].func_sel=TrialRmt::kSignal;
            TrialRmt::start(); // finite even if both the task and T1 stall
            const auto launched=ReverseSoc::now(&clock_ok);
            ok=clock_ok&&launched>=final&&launched<shot_end_alarm_-waveform&&
              duty_.owned(epoch)&&!cut_.gate()&&shotRouted()&&ReverseSoc::alarmPending(shot_alarm_);
            shot_span_us_=ok?(uint32_t)(shot_end_alarm_-launched):0;
          }
          portEXIT_CRITICAL(&route_mux_);
        }
      }
      if(!ok){stopShot(); duty_.retire();}
    }
    portEXIT_CRITICAL(&mux_);
    return ok;
  }
  void endpointBackoffPressure(uint32_t epoch,uint32_t stamp,uint32_t fresh_ms) override {
    portENTER_CRITICAL(&mux_);
    if(shot_active_&&shot_alarm_<shot_end_alarm_&&shot_epoch_==epoch&&(int32_t)(stamp-shot_pressure_t_)>0&&
       duty_.owned(epoch)&&!cut_.gate()&&shotRouted()){
      bool ok=false;const auto t=ReverseSoc::now(&ok), age=elapsedUsSince(stamp);
      const uint64_t lease=(uint64_t)fresh_ms*1000u;
      if(ok&&age<lease&&t+50u<shot_alarm_&&ReverseSoc::alarmPending(shot_alarm_)){
        const uint64_t expiry=t+lease-age;
        if(expiry>shot_alarm_){
          shot_pressure_t_=stamp;
          shot_alarm_=expiry<shot_end_alarm_?expiry:shot_end_alarm_;
          ReverseSoc::alarmAt(shot_alarm_);
        }
      }
    }
    portEXIT_CRITICAL(&mux_);
  }
#endif
  bool endpointBackoffDue() override {
    portENTER_CRITICAL(&mux_);
#if PC_ENDPOINT400_RMT
    if(shot_observe_){
      bool ok=false;const auto t=ReverseSoc::now(&ok);
      const bool due=!shot_active_||!ok||!shotRouted()||t>=shot_wall_||
        (shot_alarm_<shot_end_alarm_&&t>=shot_alarm_);
      portEXIT_CRITICAL(&mux_);return due;
    }
#endif
    const bool due=duty_.reverseNativeEnded()||duty_.reverseDue();portEXIT_CRITICAL(&mux_);return due;
  }
  void endpointBackoffEnd() override {
    portENTER_CRITICAL(&mux_);
#if PC_ENDPOINT400_RMT
    if(shot_observe_){stopShot();duty_.retire();portEXIT_CRITICAL(&mux_);return;}
#endif
    duty_.retireReverse(cut_.gate());portEXIT_CRITICAL(&mux_);
    int selected=0;uint8_t kind=0;duty_.selected(&selected,&kind);cmd_us_.store((uint16_t)selected);
  }
  bool stopButton() override {return digitalRead(board::stop)==LOW;}
  bool outputObs(pc::OutputObs* o) override {
    if(!o)return false;
    const uint8_t f=cfg_fault_.load();
    o->cfg_fault=f;o->cfg_ok=f==0;o->cmd_us=cmd_us_.load();if(duty_.live()){int selected=0;uint8_t kind=0;duty_.selected(&selected,&kind);o->cmd_us=(uint16_t)selected;}o->setup_hz=setup_hz_;
    o->timer_hz=ledc_get_freq(LEDC_HIGH_SPEED_MODE,LEDC_TIMER_0);
    o->res_bits=(uint8_t)LEDC.timer_group[0].timer[0].conf.duty_resolution;
    o->duty=LEDC.channel_group[0].channel[0].duty.duty>>4;
    o->out_sel=(uint8_t)(GPIO.func_out_sel_cfg[board::servo].func_sel&0xFFu);
    o->out_en=(GPIO.enable>>board::servo)&1u;o->in_en=(REG_READ(GPIO_PIN_MUX_REG[board::servo])&FUN_IE)!=0;
    o->int_type=(uint8_t)GPIO.pin[board::servo].int_type;
    portENTER_CRITICAL(&mux_);
    const uint32_t now=(uint32_t)micros();
    o->armed=armed_;o->armed_us=armed_?now-arm_t_:0;o->rises=rises_;o->falls=falls_;
    o->last_rise_age_us=(armed_&&have_rise_)?now-t_rise_:0xFFFFFFFFu;
    o->w_last_us=w_last_;o->w_min_us=w_min_;o->w_max_us=w_max_;o->period_us=period_;
    portEXIT_CRITICAL(&mux_);
    return true;
  }
};
// R22J196: out of class on purpose. Defined in the class it is implicitly inline, so g++ emits it as COMDAT and its literals stay in .literal.<name>, which the linker script places away from
// .iram1.N ("l32r: literal placed after use"; espressif/esp-idf#16989). This definition emits .iram1.N with .iram1.N.literal. Same symbol, signature and body.
void IRAM_ATTR Servo::cutoffIsr(void* arg){
  Servo* s=static_cast<Servo*>(arg);s->cut_.onAlarm();
  if(s->cut_.gate()&&neutralRouted())s->duty_.revoke();
#if PC_ENDPOINT400_RMT
  if(s->cut_.gate()&&shotRouted())s->duty_.revoke();
#endif
}
void IRAM_ATTR Servo::reverseIsr(void* arg){
  Servo* s=static_cast<Servo*>(arg);
  if(s->duty_.live()){portENTER_CRITICAL_ISR(&s->mux_);
    if(s->neutral_active_){s->neutralAlarmLocked();portEXIT_CRITICAL_ISR(&s->mux_);return;}
#if PC_ENDPOINT400_RMT
    if(s->shot_active_){s->shotAlarm();portEXIT_CRITICAL_ISR(&s->mux_);return;}
#endif
    const bool routed=GPIO.func_out_sel_cfg[board::servo].func_sel==LEDC_HS_SIG_OUT0_IDX;
    uint32_t epoch=0;const uint16_t width=s->duty_.onAlarm(s->cut_.gate(),&epoch);
    if(routed&&width){
      portENTER_CRITICAL_ISR(&s->route_mux_);
      ReverseSoc::ledcNeutral(0);s->attached_=s->armed_=false;
      s->startNeutralLocked(epoch,width);
      portEXIT_CRITICAL_ISR(&s->route_mux_);
    }
    if(s->cut_.gate()){s->duty_.revoke();s->cut_.enforce();}portEXIT_CRITICAL_ISR(&s->mux_);}
  else s->rev_.onAlarm();
}   // R22J213: declared and defined the same way, for the same reason
