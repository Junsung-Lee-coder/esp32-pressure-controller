// Fixed DRAM owner-aware T1 arbiter. Caller serializes publication/IRQ with its
// existing portMUX. STOP revoke never waits for that lock.
#pragma once
#include "pc_cutoff.h"
#include "pc_hal.h"
namespace pc {
template<class Soc> class NativeDuty {
 using FirstRoute=bool (*)(void*,uint32_t,uint64_t);
 uint64_t anchor_=0,expires_=0,reverse_end_=0,reverse_protect_=0;
 uint64_t session_end_=0;
 bool session_expired_=false;
 bool neutral_at_end_=false, endpoint_retreat_=false;
 uint32_t plan_serial_=0;
 void nextPlan(){if(++plan_serial_==0)++plan_serial_;}
 // Observation of this existing output path, never an input to its selector.
 uint64_t reverse_written_at_=0,reverse_effective_end_=0;
 uint32_t reverse_fires_=0,reverse_late_=0xFFFFFFFFu;
 bool reverse_written_=false,reverse_native_end_=false,reverse_armed_=false;
 uint32_t period_=100000,on_=0,normal_=1500,reverse_=1500,neutral_=1500,epoch_=0;
 volatile uint32_t revoked_=1,reserved_=0,selected_=0,stamp_=0;
 int8_t direction_=0,reverse_direction_=0;
 bool live_=false;
 PC_CUT_INLINE void select(uint64_t t,bool manual_block,bool timer_event=false,uint64_t start_before=0,FirstRoute route=nullptr,void* ctx=nullptr,bool preserve_route=false){
  const bool ending=timer_event&&((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==2&&reverse_written_&&!reverse_native_end_&&reverse_effective_end_&&t>=reverse_effective_end_;
  if(__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)||manual_block){selected_=0;expires_=0;if(!preserve_route){Soc::alarmOff();Soc::padLow();}return;}
  uint32_t us=neutral_,kind=0;uint64_t next=0;
  if(reverse_end_>t&&t<reverse_protect_){us=reverse_;kind=2;next=reverse_end_<reverse_protect_?reverse_end_:reverse_protect_;}
  else if(t>=reverse_protect_)reverse_end_=0;
  // The normal lease is independent of the reverse's fixed end.
  if(t<expires_&&(on_==period_||t<anchor_+period_)){ // fractional ON belongs to this exact cycle, never replayed
   const uint32_t elapsed=t>=anchor_?(uint32_t)(t-anchor_):0;
   const uint32_t phase=period_?elapsed%period_:0;
   const uint64_t cycle=t-phase;
   const bool on=on_&&phase<on_;
   if(!kind&&on){us=normal_;kind=1;}
   const uint64_t edge=on?(on_==period_?expires_:cycle+on_):cycle+period_;
   if(!next||edge<next)next=edge;
   if(expires_<next)next=expires_;
  }
  const uint32_t previous=__atomic_load_n(&selected_,__ATOMIC_SEQ_CST);
  if(__atomic_load_n(&reserved_,__ATOMIC_SEQ_CST)&&kind&&(previous&0xffffffu)!=(us|(kind<<16))){us=neutral_;kind=0;}
  const uint32_t selected=us|(kind<<16)|((uint32_t)(kind==1?direction_+1:kind==2?reverse_direction_+1:1)<<24);
  if(previous!=selected)__atomic_add_fetch(&stamp_,1u,__ATOMIC_SEQ_CST);
  // Every directional register write is preceded by its absolute alarm +
  // readback. A late/fired/failed arm cannot replay the selection computed above.
  if(next>t){
   Soc::alarmAt(next);
   bool clock_ok=false;const uint64_t final=Soc::now(&clock_ok);
   if(!clock_ok||final>=next||(start_before&&final>=start_before)||!Soc::alarmPending(next)||(route&&(!kind||!route(ctx,epoch_,next)))){
    expires_=reverse_end_=0;__atomic_store_n(&selected_,0u,__ATOMIC_SEQ_CST);
    if(!preserve_route){Soc::alarmOff();Soc::ackIrq();Soc::padLow();}return;
   }
  }else { if(!preserve_route)Soc::alarmOff(); if(route){expires_=0;if(!preserve_route)Soc::padLow();return;} }
  __atomic_store_n(&selected_,selected,__ATOMIC_SEQ_CST);
  if(__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)){selected_=0;Soc::alarmOff();Soc::padLow();return;}
  Soc::ledcNeutral(us*65536u/20000u);
  bool clock_ok=false;const uint64_t final=Soc::now(&clock_ok);
  if(__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)||!clock_ok||(kind&&final>=next)){
    selected_=0;expires_=reverse_end_=0;Soc::alarmOff();Soc::padLow();return;
  }
  // Use the already-read successful register-write return clock. This is a
  // source counter observation, not an electrical edge or a shaft measurement.
  if(kind==2&&us!=neutral_&&!reverse_written_){
   reverse_written_=true;reverse_written_at_=final;
   reverse_effective_end_=reverse_end_<reverse_protect_?reverse_end_:reverse_protect_;
  }
  if(ending){
   reverse_native_end_=true;++reverse_fires_;
   const uint64_t late=final-reverse_effective_end_;
   reverse_late_=late<0xFFFFFFFFull?(uint32_t)late:0xFFFFFFFFu;
  }
 }
 public:
 void begin(uint32_t epoch,bool preserve_alarm=false){nextPlan();if(!preserve_alarm){Soc::alarmOff();Soc::ackIrq();}epoch_=epoch;anchor_=expires_=reverse_end_=session_end_=0;session_expired_=neutral_at_end_=endpoint_retreat_=false;live_=true;selected_=0;reverse_written_at_=reverse_effective_end_=0;reverse_written_=reverse_native_end_=reverse_armed_=false;reverse_late_=0xFFFFFFFFu;__atomic_store_n(&revoked_,0u,__ATOMIC_SEQ_CST);}
 PC_CUT_INLINE void close(){__atomic_store_n(&revoked_,1u,__ATOMIC_SEQ_CST);__atomic_store_n(&selected_,0u,__ATOMIC_SEQ_CST);}
 PC_CUT_INLINE void revoke(){close();Soc::padLow();}
 // Caller holds the publication/IRQ mux. No begin/rearm/epoch change and,
 // critically, no write to revoked_: a concurrent genuine STOP stays final.
 PC_CUT_INLINE void retire(){
  reverse_armed_=false;
  neutral_at_end_=false;
  expires_=reverse_end_=0;Soc::alarmOff();Soc::ackIrq();
  if(__atomic_exchange_n(&selected_,0u,__ATOMIC_SEQ_CST))__atomic_add_fetch(&stamp_,1u,__ATOMIC_SEQ_CST);
  Soc::padLow();
 }
 // Separate rectangles may reuse the operation epoch only after a positive
 // pad retire. Never reset revoked_, or recycle a foreign owner's session.
 void tuneCut(){Soc::padLow();retire();}
 void resetSession(){session_end_=0;session_expired_=neutral_at_end_=endpoint_retreat_=false;}
 void tuneRetire(uint32_t epoch){if(live_&&epoch_==epoch){tuneCut();resetSession();}}
 bool neutralRetreatOwns() const {return endpoint_retreat_||reverse_armed_;}
 uint64_t neutralRetireDeadline() const {
  if(neutralRetreatOwns()||!expires_)return 0;
  bool ok=false;const auto t=Soc::now(&ok);
  return ok&&t<expires_?expires_:0;
 }
 PC_CUT_INLINE bool live()const{return live_;}
 bool handoff(uint32_t from,uint32_t to){
  // Caller holds the publication/IRQ mux. Metadata only: expired lease or UI
  // reservation need not permit a fresh edge. Never clear request-time revoke.
  if(!live_||epoch_!=from||to!=from+1u||__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST))return false;
  epoch_=to;
  return !__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST);
 }
 // Read only under the same mux as publish()/T1. A timed-out bounded
 // owner must never attach the LEDC carrier again, even to write neutral.
 bool boundedSessionStarted()const{return session_end_!=0;}
 bool tuneExpired(uint32_t epoch)const{return owned(epoch)&&session_expired_;}
 bool firstRouteEligible(uint32_t epoch)const{return owned(epoch)&&!__atomic_load_n(&reserved_,__ATOMIC_SEQ_CST);}
 bool canPublish(const NativePlan& p)const{return live_&&p.epoch==epoch_&&!__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST);}
 PC_CUT_INLINE bool owned(uint32_t epoch)const{return live_&&epoch_==epoch&&!__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST);}
 // Main116 endpoint backoff. Caller holds the publication/IRQ mux. ONE finite selection of `us` (kind 2, logical direction `dir`) with NO
 // ordinary lease under it (expires_ = 0): its native end selects neutral, never a stale normal plan. The deadline is this call's own
 // clock + ms, read immediately before select() programs the alarm, reads it back and only then writes the duty register: no moment of
 // the width exists without its deadline, and nothing (a sample, a request, a renewal) can move it later. A render reservation, a fired
 // Manual cutoff (manual_block), a STOP's revoke or a clock / alarm failure leaves it unwritten (false): the caller writes nothing else.
 bool backoff(uint32_t us,int8_t dir,uint32_t ms,uint32_t neutral,bool manual_block,bool from_tune=false){
  if(!live_||__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)||!ms||ms>1000)return false;
  bool ok=false;const uint64_t t=Soc::now(&ok);if(!ok)return false;
  const uint64_t prior=from_tune?expires_:0;
  if(from_tune&&(!prior||t>=prior||!Soc::alarmPending(prior)))return false;
  expires_=0;neutral_=neutral;reverse_=us;reverse_direction_=dir;
  reverse_end_=reverse_protect_=t+(uint64_t)ms*1000u;
  reverse_written_at_=0;reverse_effective_end_=reverse_end_;reverse_written_=reverse_native_end_=false;reverse_late_=0xFFFFFFFFu;reverse_armed_=true;
  select(t,manual_block,false,prior);
  return ((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==2&&reverse_written_&&!__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST);
 }
 // Trial-only telemetry for the distinct RMT pad owner. No LEDC update.
 bool noteShot(uint32_t epoch,uint16_t us,int8_t dir){
  if(!owned(epoch)||__atomic_load_n(&reserved_,__ATOMIC_SEQ_CST))return false;
  __atomic_store_n(&selected_,us|(2u<<16)|((uint32_t)(dir+1)<<24),__ATOMIC_SEQ_CST);
  __atomic_add_fetch(&stamp_,1u,__ATOMIC_SEQ_CST);
  return owned(epoch);
 }
 PC_CUT_INLINE void endShot(){
  if(__atomic_exchange_n(&selected_,0u,__ATOMIC_SEQ_CST))__atomic_add_fetch(&stamp_,1u,__ATOMIC_SEQ_CST);
 }
 void reserve(bool on){__atomic_store_n(&reserved_,on?1u:0u,__ATOMIC_SEQ_CST);}
 bool publish(const NativePlan& p,uint32_t owner_now,bool manual_block,
              uint64_t locked_t=0,uint32_t lease_us=0,uint32_t session_us=0,FirstRoute route=nullptr,void* ctx=nullptr,bool preserve_route=false){
  if(!live_||p.epoch!=epoch_||__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)||!p.period_ms||p.on_ms>p.period_ms||!p.lease_ms||p.lease_ms>1000)return false;
  bool ok=lease_us!=0;const uint64_t t=lease_us?locked_t:Soc::now(&ok);if(!ok){revoke();return false;}
  uint64_t prior_end=lease_us&&session_end_?expires_:0;
  if(lease_us&&session_end_&&(!expires_||t>=expires_)){if(!preserve_route)retire();return false;} // no continuation across the prior lease
  // A same-width tracking update cannot carry acquisition continuity across
  // an overdue compare (including a fractional OFF compare still pending IRQ).
  if (PC_CORE_MINIMAL && !session_end_ && !route &&
      ((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==1) {
    const uint64_t on_end=on_==period_?expires_:anchor_+on_;
    const uint64_t prior=expires_<on_end?expires_:on_end;
    if (!prior||t>=prior||!Soc::alarmPending(prior)){retire();return false;}
    prior_end=prior;
  }
  const uint32_t age=owner_now-p.anchor_ms;if(age>p.period_ms+1000u)return false;
  nextPlan(); // a new publish invalidates old captures, even at the same width
  anchor_=t-(uint64_t)age*1000u;period_=(uint32_t)p.period_ms*1000u;on_=(uint32_t)p.on_ms*1000u;
  direction_=p.direction;normal_=(uint32_t)p.on_us;neutral_=(uint32_t)p.neutral_us;expires_=t+(lease_us?lease_us:(uint32_t)p.lease_ms*1000u);
  if(p.session_ms && !session_end_) session_end_=t+(session_us?session_us:(uint32_t)p.session_ms*1000u);
  if(session_end_ && expires_>session_end_) expires_=session_end_;
  if(session_end_ && t>=session_end_) { if(!preserve_route)retire(); return false; }
#if PC_CORE_MINIMAL
  endpoint_retreat_=p.endpoint_retreat;
#endif
  neutral_at_end_=!endpoint_retreat_&&p.neutral_at_session_end&&on_==period_;
  if(reverse_end_>t&&t<reverse_protect_){
   reverse_protect_=expires_;
   if(reverse_written_)reverse_effective_end_=reverse_end_<reverse_protect_?reverse_end_:reverse_protect_;
  }
  select(t,manual_block,false,prior_end,route,ctx,preserve_route);
  // A final-write clock refusal clears expires_; that is not an applied plan.
  return !__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)&&!manual_block&&expires_!=0;
 }
 // Renewal of this exact continuous rectangle only. Do not touch LEDC or
 // renew the fixed phase wall. Check the old compare before AND after arming;
 // a pending/expired old alarm is not eligibility to resume the output.
 bool renewTune(const NativePlan& p,uint64_t t,uint32_t span){
  const uint32_t expected=(uint32_t)p.on_us|(1u<<16)|((uint32_t)(p.direction+1)<<24);
  if(!canPublish(p)||!session_end_||!expires_||t>=expires_||!span||
     __atomic_load_n(&selected_,__ATOMIC_SEQ_CST)!=expected||!Soc::alarmPending(expires_))return false;
  const uint64_t old=expires_, requested=t+span, end=requested<session_end_?requested:session_end_;
  if(end<=old){if(end==old)neutral_at_end_=!endpoint_retreat_&&p.neutral_at_session_end;return true;}
  Soc::alarmAt(end);
  bool ok=false;const uint64_t final=Soc::now(&ok);
  if(!ok||final>=old||!Soc::alarmPending(end)||!owned(p.epoch))return false;
  expires_=end;neutral_at_end_=!endpoint_retreat_&&p.neutral_at_session_end;return true;
 }
 bool tripSelectionLive(uint32_t epoch,int8_t dir,uint16_t us,uint64_t next)const{
  bool ok=false;const auto t=Soc::now(&ok);
  const uint32_t expected=uint32_t(us)|(1u<<16)|(uint32_t(dir+1)<<24);
  // A fractional PID plan can have an ON edge alarm earlier than expires_.
  return ok&&owned(epoch)&&t<next&&next<=expires_&&Soc::alarmPending(next)&&
    __atomic_load_n(&selected_,__ATOMIC_SEQ_CST)==expected;
 }
 uint32_t trackingTripCapture(uint32_t epoch,int8_t dir,uint16_t us,uint64_t next)const{
  return !session_end_&&tripSelectionLive(epoch,dir,us,next)?plan_serial_:0;
 }
 bool trackingTripHandoff(uint32_t epoch,int8_t dir,uint16_t us,uint32_t captured_stamp,
                          uint32_t plan,uint64_t next,bool drive_effective,bool neutral_safe)const{
  if(!plan||plan!=plan_serial_||session_end_||!owned(epoch)||dir!=direction_||us!=normal_)return false;
  if(stamp()==captured_stamp)return drive_effective&&tripSelectionLive(epoch,dir,us,next);
  // The only admissible intervening selection is the ordinary fractional
  // OFF edge of this exact plan. Expired leases and next cycles never count.
  if(stamp()!=captured_stamp+1u||!neutral_safe||!on_||on_>=period_||
     __atomic_load_n(&selected_,__ATOMIC_SEQ_CST)!=(neutral_|(1u<<24)))return false;
  const uint64_t cycle_end=anchor_+period_,off=anchor_+on_;
  const uint64_t own_end=expires_<cycle_end?expires_:cycle_end;
  bool ok=false;const uint64_t now=Soc::now(&ok);
  return ok&&now>=off&&now<own_end&&next==own_end&&Soc::alarmPending(next);
 }
 bool tuneDriveLive(uint32_t epoch)const{
  bool ok=false;const auto t=Soc::now(&ok);
  return ok&&owned(epoch)&&session_end_&&expires_&&t<expires_&&Soc::alarmPending(expires_)&&
    ((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==1;
 }
 bool reverseDue()const{
  if(!reverse_armed_||__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST))return false;
  bool ok=false;const uint64_t t=Soc::now(&ok);return !ok||t>=reverse_end_||t>=reverse_protect_;
 }
 uint32_t stamp()const{return __atomic_load_n(&stamp_,__ATOMIC_SEQ_CST);}
 bool acquisition(int8_t* dir,uint8_t* kind)const{const uint32_t v=__atomic_load_n(&selected_,__ATOMIC_SEQ_CST);*dir=(int8_t)((v>>24)&3u)-1;*kind=(uint8_t)((v>>16)&255u);return live_;}
 // Main115 MG90 follow-up: the same one atomic word read, plus its width field (observation only; not a register/pad readback)
 bool acquisition(int8_t* dir,uint8_t* kind,uint16_t* us)const{const uint32_t v=__atomic_load_n(&selected_,__ATOMIC_SEQ_CST);*dir=(int8_t)((v>>24)&3u)-1;*kind=(uint8_t)((v>>16)&255u);*us=(uint16_t)(v&0xffffu);return live_;}
 bool reverseNativeEnded()const{return reverse_native_end_;}
 bool reverseObservation(ReverseObs* o)const{
  if(!o)return false;
  const uint32_t v=__atomic_load_n(&selected_,__ATOMIC_SEQ_CST),kind=(v>>16)&255u,us=v&65535u;
  o->state=__atomic_load_n(&revoked_,__ATOMIC_SEQ_CST)?kCutIdle:
   (kind==2&&reverse_written_)||(!reverse_written_&&reverse_armed_)?kCutArmed:
   reverse_native_end_&&kind==0&&us==neutral_?kCutNeutral:
   reverse_native_end_&&us==0?kCutDetached:kCutIdle;
  o->fires=reverse_fires_;o->late_us=reverse_late_;o->written=reverse_written_;o->native_ended=reverse_native_end_;
  const uint64_t span=reverse_written_&&reverse_effective_end_>=reverse_written_at_?reverse_effective_end_-reverse_written_at_:0;
  o->left_us=span<0xFFFFFFFFull?(uint32_t)span:0xFFFFFFFFu;
  return true;
 }
 // Safe ending is not a fresh ordinary publication: the previous normal lease
 // must not restore a directional output behind the caller's neutral/protection.
 // Keep the owner alive; a later fresh qualified publication may resume normally.
 void retireReverse(bool manual_block){reverse_armed_=false;reverse_end_=expires_=0;bool ok=false;const uint64_t t=Soc::now(&ok);if(ok)select(t,manual_block);else revoke();}
 bool selected(int* us,uint8_t* kind)const{const uint32_t v=__atomic_load_n(&selected_,__ATOMIC_SEQ_CST);*us=(int)(v&0xffffu);*kind=(uint8_t)((v>>16)&0xffu);return true;}
 PC_CUT_INLINE uint16_t onAlarm(bool manual_block,uint32_t* neutral_epoch=nullptr){
  Soc::ackIrq();bool ok=false;const uint64_t t=Soc::now(&ok);
  if(!ok){
   const bool ended=reverse_armed_&&reverse_written_&&!reverse_native_end_&&((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==2;
   revoke();
   if(ended){reverse_native_end_=true;++reverse_fires_;reverse_late_=0xFFFFFFFFu;}
   return 0;
  }
  // A bounded operation never leaves a late LEDC frame routed after
  // its current/pressure lease or whole-operation wall. Keep session_end_
  // latched: a task that wakes up later cannot restart this expired owner.
  if(session_end_&&expires_&&t>=expires_){
   session_expired_=!manual_block&&((__atomic_load_n(&selected_,__ATOMIC_SEQ_CST)>>16)&255u)==1;
   const uint16_t n=session_expired_&&neutral_at_end_&&expires_==session_end_&&owned(epoch_)&&!neutralRetreatOwns()?(uint16_t)neutral_:0;
   if(n&&neutral_epoch)*neutral_epoch=epoch_;
   expires_=0;neutral_at_end_=false;endShot();Soc::alarmOff();Soc::padLow();return n;
  }
  select(t,manual_block,true);
  return 0;
 }
};
}
