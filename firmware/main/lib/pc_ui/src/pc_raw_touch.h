// Independent XPT2046 raw contact/release qualification; no GPIO or calibration writes.
#pragma once
#include <stdint.h>
#include <stdio.h>
namespace pc {
struct RawTouch {uint16_t x=0,y=0,z1=0,z2=4095;bool irq_low=false,valid=false;};
inline int rawStrength(const RawTouch& r){return (int)r.z1+4095-r.z2;}
inline bool rawSane(const RawTouch& r){return r.valid&&r.x<=4095&&r.y<=4095&&r.z1<=4095&&r.z2<=4095&&r.z1<=r.z2;}
inline bool rawContact(const RawTouch& r){return rawSane(r)&&r.irq_low&&r.x>=100&&r.x<=4000&&r.y>=100&&r.y<=4000&&r.z1>=120&&r.z2<=3970&&rawStrength(r)>=240;}
inline bool normalContact(const RawTouch& r,uint16_t threshold){return rawContact(r)&&rawStrength(r)>=threshold;}
class RawRecovery {
 public:enum Phase {Off,Release,Ready,Failed};
 private:Phase phase_=Off;uint32_t begin_=0,stable_=0,last_=0,edge_=0;bool stable_set_=false,pressed_=false,pending_=false;int low_=8190,high_=0,sum_=0,n_=0;uint16_t threshold_=240,baseline_=0;
 public:
 void begin(uint32_t now){phase_=Release;begin_=last_=now;stable_set_=false;pressed_=pending_=false;low_=8190;high_=sum_=n_=0;}
 void cancel(){phase_=Failed;pressed_=false;}
 Phase phase()const{return phase_;}bool pressed()const{return pressed_;}uint16_t threshold()const{return threshold_;}
 // Main118: a stopped raw stream (200 ms without a sample) still fails the recovery; the release check keeps its 15 s bound; the
 // adaptive acquisition (Ready) has NO whole-session wall-clock cap -- the user paces it (per-target pause lives in Ui::tick).
 void tick(uint32_t now){if((int32_t)(now-begin_)<0)return;if((phase_==Release||phase_==Ready)&&now-last_>200)cancel();if(phase_==Release&&now-begin_>=15000)cancel();}
 bool sample(const RawTouch& r,uint32_t now){
  if(phase_==Off||phase_==Failed)return false;
  if((int32_t)(now-begin_)<0||(int32_t)(now-last_)<=0)return false; // queued pre-admission/duplicate evidence is not current
  if(now-last_>100){stable_set_=false;low_=8190;high_=sum_=n_=0;}
  last_=now;
  if(!rawSane(r)){cancel();return false;}
  int z=rawStrength(r);
  if(phase_==Release){
   bool released=!r.irq_low&&r.z1<=200&&r.z2>=3900&&z<=350;
   if(!released){stable_set_=false;low_=8190;high_=sum_=n_=0;return false;}
   if(!stable_set_){stable_=now;stable_set_=true;}
   low_=z<low_?z:low_;high_=z>high_?z:high_;sum_+=z;++n_;
   if(high_-low_>40){stable_set_=false;low_=8190;high_=sum_=n_=0;return false;}
   if(now-stable_>=600&&n_>=40){baseline_=(uint16_t)(sum_/n_);threshold_=(uint16_t)(baseline_+200);if(threshold_<240)threshold_=240;if(threshold_>1800){cancel();return false;}phase_=Ready;edge_=now;}
   return false;
  }
  bool down=rawContact(r)&&z>=threshold_+80;
  bool up=!r.irq_low&&z<=baseline_+60&&r.z1<=200&&r.z2>=3900;
  bool candidate=pressed_?!up:down;
  if(candidate==pressed_){pending_=false;return false;}
  if(!pending_){edge_=now;pending_=true;return false;}
  if(now-edge_<(pressed_?60u:30u))return false;
  pressed_=candidate;pending_=false;return true;
 }
};
// R22J159 passive evidence for the stopped-only `qual touch` page: one bit per failed rawContact()/normalContact() conjunct
// (0 iff normalContact; 0 without kRfThreshold iff rawContact). Observation only: never an input owner, threshold or calibration.
static const uint16_t kRfInvalid=1,kRfOrder=2,kRfIrqHigh=4,kRfXLow=8,kRfXHigh=16,kRfYLow=32,kRfYHigh=64,kRfZ1Low=128,kRfZ2High=256,kRfWeak=512,kRfThreshold=1024;
inline uint16_t rawFailures(const RawTouch& r,uint16_t threshold){
 const int z=rawStrength(r);
 return (uint16_t)((!r.valid||r.x>4095||r.y>4095||r.z1>4095||r.z2>4095?kRfInvalid:0)|(r.z1>r.z2?kRfOrder:0)|(!r.irq_low?kRfIrqHigh:0)|
  (r.x<100?kRfXLow:0)|(r.x>4000?kRfXHigh:0)|(r.y<100?kRfYLow:0)|(r.y>4000?kRfYHigh:0)|
  (r.z1<120?kRfZ1Low:0)|(r.z2>3970?kRfZ2High:0)|(z<240?kRfWeak:0)|(z<(int)threshold?kRfThreshold:0));
}
class TouchDiag {
 public:
 struct Sample {bool set=false;uint32_t t_ms=0;RawTouch raw;uint16_t fail=0;int16_t x=-1,y=-1;};
 // Producer (input task): every acquired sample, its duration and whether the GUI queue accepted it.
 void sample(const RawTouch& r,uint16_t threshold,int16_t x,int16_t y,uint32_t t_ms,uint32_t us,bool queued){
  Sample s;s.set=true;s.t_ms=t_ms;s.raw=r;s.fail=rawFailures(r,threshold);s.x=x;s.y=y;
  const bool contact=(s.fail&~kRfThreshold)==0;
  ++samples_;if(r.irq_low)++irq_low_;if(contact)++contact_;if(!s.fail)++normal_;if(queued)++queued_;else ++queue_full_;
  if(samples_>1){if(r.irq_low&&!irq_)++irq_down_;if(!r.irq_low&&irq_)++irq_up_;if(contact&&!contact_now_)++contact_down_;if(!contact&&contact_now_)++contact_up_;}
  irq_=r.irq_low;contact_now_=contact;
  us_min_=samples_==1||us<us_min_?us:us_min_;us_max_=us>us_max_?us:us_max_;
  last_=s;if(r.irq_low)last_irq_=s;if(contact)last_contact_=s;
  if(!(s.fail&kRfInvalid)&&(!strongest_.set||rawStrength(r)>rawStrength(strongest_.raw)))strongest_=s;
 }
 // Bounded page; source 0 default map, 1 legacy "affine", 2 TouchStore record. Counters wrap modulo 2^32.
 bool page(uint8_t source,uint32_t generation,uint16_t threshold,const float* m,char* out,size_t cap)const{
  static const char* const sources[]={"default","legacy","record"};
  int n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"touch\",\"units\":\"raw12/ms/us\",\"samples\":%u,\"irq_low\":%u,\"contact\":%u,\"normal\":%u,\"irq_down\":%u,\"irq_up\":%u,\"contact_down\":%u,\"contact_up\":%u,\"queued\":%u,\"queue_full\":%u,\"sample_us\":[%u,%u],"
   "\"map\":{\"source\":\"%s\",\"generation\":%u,\"threshold\":%u,\"m\":[%.7g,%.7g,%.7g,%.7g,%.7g,%.7g]}",
   (unsigned)samples_,(unsigned)irq_low_,(unsigned)contact_,(unsigned)normal_,(unsigned)irq_down_,(unsigned)irq_up_,(unsigned)contact_down_,(unsigned)contact_up_,(unsigned)queued_,(unsigned)queue_full_,
   (unsigned)(samples_?us_min_:0),(unsigned)us_max_,sources[source<3?source:0],(unsigned)generation,(unsigned)threshold,(double)m[0],(double)m[1],(double)m[2],(double)m[3],(double)m[4],(double)m[5]);
  const char* names[]={"last","last_irq","strongest","last_contact"};const Sample* rows[]={&last_,&last_irq_,&strongest_,&last_contact_};
  for(int i=0;i<4&&n>=0&&(size_t)n<cap;++i){const Sample& s=*rows[i];int k;
   if(!s.set)k=snprintf(out+n,cap-(size_t)n,",\"%s\":null",names[i]);
   else k=snprintf(out+n,cap-(size_t)n,",\"%s\":{\"t\":%u,\"irq_low\":%d,\"z1\":%u,\"z2\":%u,\"x\":%u,\"y\":%u,\"z\":%d,\"fail\":%u,\"sx\":%d,\"sy\":%d}",names[i],(unsigned)s.t_ms,s.raw.irq_low?1:0,
    (unsigned)s.raw.z1,(unsigned)s.raw.z2,(unsigned)s.raw.x,(unsigned)s.raw.y,rawStrength(s.raw),(unsigned)s.fail,(int)s.x,(int)s.y);
   if(k<0)return false;
   n+=k;
  }
  if(n>=0&&(size_t)n<cap)n+=snprintf(out+n,cap-(size_t)n,"}");
  return n>=0&&(size_t)n<cap;
 }
 private:
 uint32_t samples_=0,irq_low_=0,contact_=0,normal_=0,irq_down_=0,irq_up_=0,contact_down_=0,contact_up_=0,queued_=0,queue_full_=0,us_min_=0,us_max_=0;
 bool irq_=false,contact_now_=false;Sample last_,last_irq_,strongest_,last_contact_;
};
} // namespace pc
