// R15A bounded passive qualification capture. No allocation, formatting, I/O or locks.
#pragma once
#include <stdint.h>
#include <atomic>
namespace pc {
enum QualTag { qNativeTick, qAppTick, qLockWait, qLockHeld, qPrepare, qSlice, qCompletion, qLiveTail, qTags };
enum QualEvent { qStopDetected, qStopRequest, qStopHandled, qNeutral, qDetach, qMove, qEvents };
struct QualMetric { uint32_t visits=0, max_us=0; };
struct QualSnapshot {
 bool time_available=false; uint32_t missed=0;
 QualMetric timing[qTags];
 uint32_t event_n[qEvents]={}, event_ms[qEvents]={};
 uint32_t sensor_n[2]={}, acquisition_gap_ms[2]={}, publication_gap_ms[2]={}, publication_lag_ms[2]={};
 uint32_t move_before_ms=0, move_after_ms=0, safe_before_ms=0, safe_after_ms=0;
};
class Qualification {
 typedef uint32_t (*Clock)(void*);
 Clock clock_=nullptr;void* ctx_=nullptr;
 struct Metric {std::atomic<uint32_t> n{0}, max{0};} timing_[qTags];
 struct Event {std::atomic<uint32_t> n{0},t{0};} events_[qEvents];
 struct Sensor {std::atomic<uint32_t> n{0},a{0},p{0},ag{0},pg{0},lag{0};} sensors_[2];
 std::atomic<uint32_t> missed_{0},mb_{0},ma_{0},sb_{0},sa_{0};
 void maximum(std::atomic<uint32_t>& a,uint32_t v) {
  uint32_t old=a.load();for(unsigned n=0;n<4;++n){if(v<=old||a.compare_exchange_weak(old,v))return;}missed_.fetch_add(1);
 }
 public:
 // Configured once before tasks. No reconfiguration during capture.
 void configure(Clock c,void* ctx){clock_=c;ctx_=ctx;}
 bool available()const{return clock_!=nullptr;}
 uint32_t now()const{return clock_?clock_(ctx_):0;}
 void record(QualTag tag,uint32_t start){timing_[tag].n.fetch_add(1);if(clock_)maximum(timing_[tag].max,now()-start);}
 void event(QualEvent e,uint32_t t){events_[e].t.store(t);events_[e].n.fetch_add(1);}
 void edge(bool move,uint32_t before,uint32_t after){if(move){mb_.store(before);ma_.store(after);}else{sb_.store(before);sa_.store(after);}}
 void sensor(unsigned i,uint32_t acquired,uint32_t published){
  Sensor& x=sensors_[i];const uint32_t n=x.n.fetch_add(1);if(n){const int32_t gap=(int32_t)(acquired-x.a.load());if(gap>0)maximum(x.ag,(uint32_t)gap);maximum(x.pg,published-x.p.load());}
  x.a.store(acquired);x.p.store(published);const int32_t lag=(int32_t)(published-acquired);if(lag>=0)maximum(x.lag,(uint32_t)lag);
 }
 void snapshot(QualSnapshot* o)const{
  *o=QualSnapshot();o->time_available=available();o->missed=missed_.load();
  for(int i=0;i<qTags;++i){o->timing[i].visits=timing_[i].n.load();o->timing[i].max_us=timing_[i].max.load();}
  for(int i=0;i<qEvents;++i){o->event_n[i]=events_[i].n.load();o->event_ms[i]=events_[i].t.load();}
  for(int i=0;i<2;++i){o->sensor_n[i]=sensors_[i].n.load();o->acquisition_gap_ms[i]=sensors_[i].ag.load();o->publication_gap_ms[i]=sensors_[i].pg.load();o->publication_lag_ms[i]=sensors_[i].lag.load();}
  o->move_before_ms=mb_.load();o->move_after_ms=ma_.load();o->safe_before_ms=sb_.load();o->safe_after_ms=sa_.load();
 }
};
class QualScope {
 Qualification* q_;QualTag tag_;uint32_t t_;
 public:QualScope(Qualification* q,QualTag tag):q_(q),tag_(tag),t_(q?q->now():0){}
 ~QualScope(){if(q_)q_->record(tag_,t_);}
 QualScope(const QualScope&)=delete;QualScope& operator=(const QualScope&)=delete;
};
} // namespace pc
