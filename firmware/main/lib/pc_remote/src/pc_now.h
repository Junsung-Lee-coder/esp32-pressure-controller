#pragma once
#include "pc_ota.h"
#include "pcr_store.h"
namespace r3 {
static const size_t NOW_SIZE=80;
enum Kind:uint8_t {Query=1,Offer=2,Press=3,Stop=4,Pair=5,Ack=6,FwStart=7};   // FwStart: BASE-CACHED REMOTE OTA (pair + transfer request)
struct WakePlan { bool suppressReleaseWake; int level; };
inline WakePlan wakePlan(bool held) { WakePlan p={held,held?1:0};return p; }
template<class Pin> inline WakePlan prepareWake(Pin& pin) {
 bool held=pin.digitalLow();pin.rtcInputPullup();return wakePlan(held);
}
inline uint64_t u64(const uint8_t*p){return uint64_t(u32(p))|(uint64_t(u32(p+4))<<32);}
inline void put64(uint8_t*p,uint64_t n){put32(p,uint32_t(n));put32(p+4,uint32_t(n>>32));}
struct NowPacket {
 uint8_t b[NOW_SIZE]={};
 void init(Kind k,uint64_t counter,const uint8_t src[6],const uint8_t dst[6]){memset(b,0,sizeof(b));memcpy(b,"PCN3",4);b[4]=k;b[5]=CHANNEL;put64(b+8,counter);memcpy(b+36,src,6);memcpy(b+42,dst,6);}
 void sign(const uint8_t key[32]){pcr::hmac_sha256(key,32,b,48,b+48);}
 bool valid(const uint8_t key[32],const uint8_t src[6],const uint8_t dst[6])const{uint8_t t[32];pcr::hmac_sha256(key,32,b,48,t);return !memcmp(b,"PCN3",4)&&b[5]==CHANNEL&&b[7]==0&&!memcmp(b+36,src,6)&&!memcmp(b+42,dst,6)&&pcr::ct_equal(t,b+48,32);}
};
// Same dual-slot durable record implementation as audited BLE. TX reserves 64 counters BEFORE use.
// Optional epoch-bound counter backend. Legacy records and callers remain unchanged.
class CounterBacking {public:virtual ~CounterBacking(){};virtual bool loadCounter(uint64_t&)=0;virtual bool saveCounter(uint64_t)=0;};
class Counters {
 pcr::SlotRecord rec_;CounterBacking* backing_;uint64_t high_=0,next_=1,end_=0;bool ok_=false;
 public:
 Counters(pcr::Storage&s,const char*base,CounterBacking*b=nullptr):rec_(s,base),backing_(b){}
 bool begin(bool allowFresh){high_=0;next_=1;end_=0;ok_=false;if(backing_){ok_=backing_->loadCounter(high_);return ok_;}uint8_t b[8];size_t n=0;bool found=rec_.load(b,8,&n);if(found&&n==8){high_=u64(b);ok_=true;}else if(allowFresh){high_=0;ok_=save(0);}return ok_;}
 bool save(uint64_t n){if(backing_){if(!backing_->saveCounter(n))return false;high_=n;return true;}uint8_t b[8];put64(b,n);if(!rec_.store(b,8))return false;high_=n;return true;}
 bool next(uint64_t&n){if(!ok_)return false;if(next_>end_){if(high_>UINT64_MAX-64)return false;uint64_t start=high_+1;if(!save(high_+64)){ok_=false;return false;}next_=start;end_=high_;}n=next_++;return true;}
 bool accept(uint64_t n){if(!ok_||n<=high_)return false;if(!save(n)){ok_=false;return false;}return true;}
 // RAM high-water for the one RX command that must not wait for flash: a Program lifecycle START while that run owns the output
 // (NowMain). Its replay guard stays the per-Query challenge, the STOP epoch and the Program serial; the next durable accept() writes past it.
 bool acceptRam(uint64_t n){if(!ok_||n<=high_)return false;high_=n;return true;}
 uint64_t high()const{return high_;}
};
// Cold boot must see a stable release, and a button wake must still be held on first observation.
// Long emits only pairing; short emits only after debounced release. No tap-on-released-wake guess.
class SleepButton {
 bool cold_,ready_=false,raw_=false,down_=false,long_=false;uint32_t change_=0,start_=0;
 public:
 SleepButton(bool buttonWake,bool low,uint32_t now):cold_(!buttonWake),raw_(low),change_(now){ready_=buttonWake&&low;}
 int sample(bool low,uint32_t now){
  if(low!=raw_){raw_=low;change_=now;}
  if(uint32_t(now-change_)<30)return 0;
  if(!ready_){if(!low){ready_=true;cold_=false;}return 0;}
  if(cold_)return 0;
  // Debounce validates the LOW edge; its stable raw interval already counts.
  if(low&&!down_){down_=true;start_=change_;long_=false;}
  if(low&&down_&&!long_&&uint32_t(now-start_)>=3000){long_=true;return 2;}
  if(!low&&down_){
   down_=false;
   // HIGH may be the very first sample at the 3000ms boundary. Use the
   // validated release edge, not the extra release-debounce time.
   if(!long_){long_=uint32_t(change_-start_)>=3000;return long_?2:1;}
  }
  return 0;
 }
 bool held()const{return raw_;}
 // A HIGH raw sample is not idle while a recognized press awaits release debounce.
 bool pending()const{return raw_||down_;}
};
}
