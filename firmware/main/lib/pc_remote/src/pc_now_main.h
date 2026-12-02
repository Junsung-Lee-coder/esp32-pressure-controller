#pragma once
#include "pc_now.h"
// Remote button: START when idle, STOP while active. The Offer reports "active" (bit 0) so the remote answers with a Stop frame;
// a Press that arrives while active is also a STOP. A STOP is authenticated (bound peer, HMAC, fresh per-Query challenge) and acts
// BEFORE any storage reservation or epoch/maintenance check: it never waits for flash and is never refused for being stale.
#define PC_NOW_LIFECYCLE_START 1
namespace r3 {
class NowSink {
 public:virtual ~NowSink(){};
 virtual uint32_t epoch()=0;virtual bool active()=0;virtual bool maintenance()=0;
 // Program lifecycle START while the Main runs (aligned / re-prepared / natural-end hold): ready() = the App would start it now
 // (fresh, qualified, current lifecycle serial); start() = do it. No flash may be written there (the run owns the output), so the
 // receiver keeps that counter in RAM. Defaults (portable / legacy sinks): no such state.
 virtual bool lifecycleReady(uint32_t epoch){(void)epoch;return false;}
 virtual bool lifecycleStart(uint32_t epoch){(void)epoch;return false;}
 virtual bool pairAllowed()=0;virtual bool pairCommit()=0;
 // Existing portable/legacy sinks have no window identity (0). Native App binds its real consent generation.
 virtual uint32_t pairWindow(){return 0;}
 virtual bool pairCommitAt(uint32_t window){return window==pairWindow()&&pairCommit();}
 virtual void stop()=0;virtual bool press(uint32_t epoch)=0;
 virtual void random(uint8_t*,size_t)=0;
 // Must atomically reserve the real App/output gate; not a detached precheck.
 virtual bool storageEnter(uint32_t epoch)=0;
 virtual void storageExit()=0;
 // ---- BASE-CACHED REMOTE OTA (defaults: feature absent). cap = the 20-byte RCAP block of the authenticated, fresh
 // Query (all zero from legacy remotes). learned(): every such Query. fwAvailable(): may the Offer advertise a cached
 // image for this remote (only asked while pairAllowed()). fwBegin(): after a committed FwStart pairing; true = the
 // transfer session (PCF1, session id = the FwStart counter) is armed and the radio stays up for it.
 virtual void learned(const uint8_t cap[20]){(void)cap;}
 virtual bool fwAvailable(const uint8_t cap[20]){(void)cap;return false;}
 virtual bool fwBegin(uint64_t session,const uint8_t cap[20]){(void)session;(void)cap;return false;}
};
class NowMain {
 Counters& count_;NowSink& sink_;uint8_t key_[32],self_[6],peer_[6],offer_[16]={},cap_[20]={};
 uint64_t counter_=0;uint32_t epoch_=0,at_=0,offerWindow_=0;bool paired_=false;uint8_t disposition_=2;
 public:
 NowMain(Counters&c,NowSink&s):count_(c),sink_(s){}
 void begin(const uint8_t*k,const uint8_t*self,const uint8_t*peer,bool paired){memcpy(key_,k,32);memcpy(self_,self,6);memcpy(peer_,peer,6);paired_=paired;counter_=0;disposition_=2;}
 void unpair(){paired_=false;counter_=0;}
 bool receive(const uint8_t*src,const uint8_t*data,size_t len,uint32_t receiptEpoch,uint32_t now,NowPacket&reply){
  if(len!=NOW_SIZE||memcmp(src,peer_,6))return false;NowPacket p;memcpy(p.b,data,len);if(!p.valid(key_,peer_,self_))return false;
  uint64_t ctr=u64(p.b+8);uint8_t kind=p.b[4];
  if(kind==Query){if(ctr<=count_.high())return false;sink_.random(offer_,16);counter_=ctr;epoch_=sink_.epoch();at_=now;offerWindow_=sink_.pairWindow();
   memcpy(cap_,p.b+16,20);sink_.learned(cap_);
   const bool fw=!sink_.active()&&sink_.pairAllowed()&&sink_.fwAvailable(cap_);   // bit 1: a cached remote image is offered
   // bit 0: active (Run / Tune / jog / calibration / a waiting request) -> the remote sends a Stop frame
   reply.init(Offer,ctr,self_,peer_);memcpy(reply.b+16,offer_,16);put32(reply.b+32,epoch_);reply.b[6]=uint8_t((sink_.active()?1:0)|(fw?2:0));reply.sign(key_);return true;}
  if(kind!=Pair&&kind!=Press&&kind!=Stop&&kind!=FwStart)return false;
  const bool pairing=kind==Pair||kind==FwStart;
  if(ctr==count_.high()){reply.init(Ack,ctr,self_,peer_);reply.b[6]=disposition_;reply.sign(key_);return true;}
  if(ctr<count_.high()||ctr!=counter_||uint32_t(now-at_)>2500||!pcr::ct_equal(p.b+16,offer_,16))return false;
  uint32_t ep=u32(p.b+32);
  if(!pairing&&!paired_)return false;
  // STOP (a Stop frame, or a Press while active and no Program lifecycle Start applies): act first, then record the counter.
  // While a run owns the output no storage reservation exists, so the counter takes the RAM high-water (as the lifecycle Start
  // does); its replay guard stays the per-Query challenge. Either way the Ack reports the STOP that already acted.
  if(kind==Stop||(kind==Press&&sink_.active()&&!sink_.lifecycleReady(ep))){
   sink_.stop();
   bool counted=false;
   {
    struct Hold { NowSink&s;bool ok;Hold(NowSink&v,uint32_t e):s(v),ok(s.storageEnter(e)){}~Hold(){if(ok)s.storageExit();} } hold(sink_,sink_.epoch());
    counted=hold.ok&&count_.accept(ctr);
   }
   if(!counted&&!count_.acceptRam(ctr))return false;
   disposition_=1;counter_=0;
   reply.init(Ack,ctr,self_,peer_);reply.b[6]=disposition_;reply.sign(key_);return true;
  }
  if(ep!=epoch_||ep!=receiptEpoch||ep!=sink_.epoch()||sink_.maintenance())return false;
  if(pairing&&(!sink_.pairAllowed()||sink_.active()||offerWindow_!=sink_.pairWindow()))return false;
  bool accepted=false;
  if(kind==Press&&sink_.lifecycleReady(ep)){
   // Program aligned / re-prepared / natural-end hold: that run owns the output, so no flash write and no storage hold here
   // (a hold would revoke its native output; a flash stall would starve its fresh sensors). RAM high-water, then the App rechecks.
   if(!count_.acceptRam(ctr))return false;
   accepted=sink_.lifecycleStart(ep);
  }else{
   {
    struct Hold { NowSink&s;bool ok;Hold(NowSink&v,uint32_t e):s(v),ok(s.storageEnter(e)){}~Hold(){if(ok)s.storageExit();} } hold(sink_,ep);
    if(!hold.ok)return false; // busy (running / attached / storage): an ordinary press is simply not taken -- never a STOP
    if(ep!=sink_.epoch()||sink_.maintenance())return false;
    if(pairing&&(!sink_.pairAllowed()||offerWindow_!=sink_.pairWindow()))return false;
    if(!count_.accept(ctr))return false;
    if(pairing){accepted=ep==sink_.epoch()&&sink_.pairAllowed()&&sink_.pairCommitAt(offerWindow_);if(accepted)paired_=true;}
   } // release the reservation before any legitimate start; App rechecks captured epoch.
   if(kind==Press)accepted=sink_.press(ep);
  }
  // FwStart: paired first (a transfer failure never undoes the pairing), then the transfer session; Ack 3 = both.
  const bool fw=kind==FwStart&&accepted&&sink_.fwBegin(ctr,cap_);
  disposition_=fw?3:accepted?1:2;counter_=0;
  reply.init(Ack,ctr,self_,peer_);reply.b[6]=disposition_;reply.sign(key_);return true;
 }
};
}
