// R15A ESP-IDF/Arduino target adapter. SDK units are bytes, never multiply by sizeof(StackType_t).
#pragma once
#include "pc_app.h"
#include <stdio.h>
#include <string.h>
namespace pc {
class NativeQualification {
 public:enum Task { Control,Pressure,Input,ConsoleTask,Radio,Ble,Loop,Tasks };
 private:
 struct Slot {TaskHandle_t handle=nullptr;std::atomic<int> created{0};std::atomic<uint32_t> beats{0},last{0};std::atomic<uint32_t> bytes{0};} tasks_[Tasks];
 public:
 bool create(Task id,TaskFunction_t fn,const char* name,uint32_t bytes,UBaseType_t priority,BaseType_t core){
  Slot& x=tasks_[id];x.bytes.store(bytes,std::memory_order_relaxed);
  const BaseType_t rc=xTaskCreatePinnedToCore(fn,name,bytes,nullptr,priority,&x.handle,core);
  const bool ok=rc==pdPASS&&x.handle!=nullptr;x.created.store(ok?1:-1,std::memory_order_release);return ok;
 }
 void loopHandle(){tasks_[Loop].handle=xTaskGetCurrentTaskHandle();tasks_[Loop].created.store(tasks_[Loop].handle?1:-1);}
 void beat(Task id,uint32_t t){tasks_[id].last.store(t);tasks_[id].beats.fetch_add(1);}
 bool required(bool ble,bool radio=true)const{for(int i=0;i<Tasks;++i)if((i!=Ble||ble)&&(i!=Radio||radio)&&tasks_[i].created.load()!=1)return false;return true;}
 // Passive console-only read. No stack/heap API or formatting runs in control/capture.
 bool page(App& app,const char* sec,char* out,size_t cap){
  if(app.controlActive())return false; // stopped-only observation, never a control input
  QualSnapshot q;app.qualification().snapshot(&q);int n=-1;
  if(!strcmp(sec,"timing")){
   n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"timing\",\"time_available\":%s,\"units\":\"us\",\"missed\":%u,\"native_tick\":[%u,%u],\"app_tick\":[%u,%u],\"lock_wait\":[%u,%u],\"lock_held\":[%u,%u],\"prepare\":[%u,%u],\"slice\":[%u,%u],\"completion\":[%u,%u],\"live_tail\":[%u,%u]}",q.time_available?"true":"false",(unsigned)q.missed,
    (unsigned)q.timing[0].visits,(unsigned)q.timing[0].max_us,(unsigned)q.timing[1].visits,(unsigned)q.timing[1].max_us,(unsigned)q.timing[2].visits,(unsigned)q.timing[2].max_us,(unsigned)q.timing[3].visits,(unsigned)q.timing[3].max_us,(unsigned)q.timing[4].visits,(unsigned)q.timing[4].max_us,(unsigned)q.timing[5].visits,(unsigned)q.timing[5].max_us,(unsigned)q.timing[6].visits,(unsigned)q.timing[6].max_us,(unsigned)q.timing[7].visits,(unsigned)q.timing[7].max_us);
  }else if(!strcmp(sec,"events")){
   n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"events\",\"units\":\"ms\",\"detected\":[%u,%u],\"requested\":[%u,%u],\"handled\":[%u,%u],\"neutral\":[%u,%u],\"detach\":[%u,%u],\"move\":[%u,%u],\"move_hal\":[%u,%u],\"safe_hal\":[%u,%u]}",(unsigned)q.event_n[0],(unsigned)q.event_ms[0],(unsigned)q.event_n[1],(unsigned)q.event_ms[1],(unsigned)q.event_n[2],(unsigned)q.event_ms[2],(unsigned)q.event_n[3],(unsigned)q.event_ms[3],(unsigned)q.event_n[4],(unsigned)q.event_ms[4],(unsigned)q.event_n[5],(unsigned)q.event_ms[5],(unsigned)q.move_before_ms,(unsigned)q.move_after_ms,(unsigned)q.safe_before_ms,(unsigned)q.safe_after_ms);
  }else if(!strcmp(sec,"sensors")){
   n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"sensors\",\"units\":\"ms\",\"pressure\":[%u,%u,%u,%u],\"current\":[%u,%u,%u,%u]}",(unsigned)q.sensor_n[0],(unsigned)q.acquisition_gap_ms[0],(unsigned)q.publication_gap_ms[0],(unsigned)q.publication_lag_ms[0],(unsigned)q.sensor_n[1],(unsigned)q.acquisition_gap_ms[1],(unsigned)q.publication_gap_ms[1],(unsigned)q.publication_lag_ms[1]);
  }else if(!strcmp(sec,"heap")){
   const uint32_t caps=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
   n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"heap\",\"caps\":\"INTERNAL|8BIT\",\"units\":\"bytes\",\"free\":%u,\"minimum_free\":%u,\"largest_now\":%u}",(unsigned)heap_caps_get_free_size(caps),(unsigned)heap_caps_get_minimum_free_size(caps),(unsigned)heap_caps_get_largest_free_block(caps));
  }else if(!strcmp(sec,"tasks0")||!strcmp(sec,"tasks1")){
   const unsigned begin=sec[5]=='0'?0:4,end=begin==0?4:Tasks;
   n=snprintf(out,cap,"{\"ok\":true,\"qual\":\"%s\",\"units\":\"bytes\",\"tasks\":[",sec);
   for(unsigned i=begin;i<end&&n>=0&&(size_t)n<cap;++i){const Slot& x=tasks_[i];const int created=x.created.load(std::memory_order_acquire);const uint32_t beats=x.beats.load();char hwm[24]="null";
    if(created==1&&x.handle)snprintf(hwm,sizeof hwm,"%u",(unsigned)uxTaskGetStackHighWaterMark(x.handle));
    const int k=snprintf(out+n,cap-(size_t)n,"%s{\"id\":%u,\"created\":%d,\"beats\":%u,\"last_ms\":%u,\"configured\":%u,\"free_min\":%s}",i==begin?"":",",i,created,(unsigned)beats,(unsigned)x.last.load(),(unsigned)x.bytes.load(std::memory_order_relaxed),hwm);if(k<0)return false;n+=k;
   }
   if(n>=0&&(size_t)n<cap)n+=snprintf(out+n,cap-(size_t)n,"]}");else return false;
  }
  return n>=0&&(size_t)n<cap;
 }
};
// Exactly the native control task iteration, shared with the contained HOST target shim.
inline void nativeControlIteration(App& app,NativeQualification& q,uint32_t& seq){
 CurrentSample c;c.seq=++seq;int8_t before=0,after=0;uint8_t bk=0,ak=0;uint16_t bus=0,aus=0;
 const uint32_t epoch=app.inputEpoch(),stamp=app.nativeStamp();const bool have=app.nativeAcquisition(&before,&bk,&bus);
 const bool drive=PC_CORE_MINIMAL&&have&&bk==1&&app.tripSelectionLive(epoch,before,bus);
 c.pin_mv=analogReadMilliVolts(board::current);c.t_ms=millis();
 // Both sides of the ADC conversion must name the same effective width,
 // direction and selection/epoch. A carrier latch during ADC is ambiguous.
 const bool have_after=app.nativeAcquisition(&after,&ak,&aus);
 const bool drive_after=drive&&have_after&&ak==1&&app.tripSelectionLive(epoch,after,aus);
 const bool same=have_after&&have&&stamp==app.nativeStamp()&&before==after&&bk==ak&&bus==aus&&epoch==app.inputEpoch();
 c.provenance=same?1:2;c.drive_kind=same?ak:0;c.drive_dir=same?after:0;
 c.drive_us=same?aus:0;
 c.native_epoch_bound=same;c.native_epoch=epoch;c.native_stamp=stamp;
 c.native_drive_live=same&&drive_after;
 c.valid=c.pin_mv>=200&&c.pin_mv<=3250;app.onCurrent(c);app.tickControl(millis());q.beat(NativeQualification::Control,millis());
}
} // namespace pc
