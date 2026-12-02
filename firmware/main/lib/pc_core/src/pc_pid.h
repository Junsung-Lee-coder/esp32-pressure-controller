// Qualified incremental PID + bounded FOPDT identification. No hardware/storage.
#pragma once
#include "pc_qualification.h"
#include "pc_types.h"
#include "pc_current.h"
#include <string.h>
#include <math.h>
namespace pc {
inline bool validPid(const PidConfig& c) {
 return c.valid && isfinite(c.kp)&&c.kp>0&&c.kp<=100 && isfinite(c.ki)&&c.ki>0&&c.ki<=100 &&
 isfinite(c.kd)&&c.kd>=0&&c.kd<=2000 && isfinite(c.gain)&&c.gain>=0.001f&&c.gain<=20 &&
 isfinite(c.tau_s)&&c.tau_s>0.05f&&c.tau_s<=20 && isfinite(c.dead_s)&&c.dead_s>=0&&c.dead_s<=25 &&
 c.wait_ms>=500&&c.wait_ms<=65000 &&
 // Newly supported fast controllers must retain the qualified bandwidth floor.
 // Existing >=.3 s saved records remain byte/schema compatible, not retuned at boot.
 (c.tau_s>=.3f || (c.gain*c.ki*(2+c.dead_s*.5f)<=1.00001f &&
  fabsf(c.kp-c.ki*(c.tau_s+c.dead_s*.5f))<=.0001f*fmaxf(1,c.kp) &&
  fabsf(c.kd-c.kp*c.tau_s*c.dead_s/(2*c.tau_s+c.dead_s))<=.0001f*fmaxf(1,c.kd) &&
  c.wait_ms>=(uint32_t)fmaxf(500,ceilf((c.dead_s+2*c.tau_s)*1000))));
}
// ---------------------------------------------------------------- R21A speed-command controller
// The command is a signed servo PWM offset from neutral_us (microseconds), NOT a measured shaft RPM. A continuous
// rotation servo has a near-neutral dead zone, a load/direction dependent and generally nonlinear speed curve and
// gearbox backlash; there is no shaft feedback. Pressure is a lagged function of valve position, so from the
// command to pressure the plant is integrating: y = k'(|u|-u0) e^{-Ls} / (s (tau s + 1)) above the dead zone u0.
// R22: the speed curve (sustained rate per PWM offset, start offset, start jump) is identified by measured-statistics
// rate probes (pc_rate.h); k' is never assumed proportional to |u| and nothing is converted from time-mode gains.
static const float kSpdLambdaFloorS = 1.0f;     // desired closed-loop time-constant floor, s (see docs/R21A-SPEED-CONTROL.md)
static const uint32_t kSpdGapMs = 1000;         // sample gap that restarts integration/derivative (no stale interval)
// Coefficient usability is independent of model measurement. Canonical model-absent zeros
// mean NOT MEASURED; they never become an identified zero-delay plant.
// Factory v0.1.30: 400 us / 1200 mmH2O, no learned offsets or I/D.
inline SpeedConfig makeInitialPressureController() {
 SpeedConfig v;v.valid=true;v.kp=400.0f/1200.0f;return v;
}
inline const SpeedConfig& initialPressureController() {
 static const SpeedConfig c=makeInitialPressureController();
 return c;
}
// R19: supervised Tune placement/return only (the pre-measurement move to the requested level and every return
// to it between repeated attempts). Not the saved PID or the Manual/Program default, which keep initialPressureController();
// R21: the low-confidence Tune proposal uses this Kp (shrunk by its evidence ratio) only as its Kp ceiling. Kp us/mm, Ki us/(mm*s), no D.
inline SpeedConfig makeTunePlacementController() {
 SpeedConfig v;v.valid=true;v.kp=1.0f;v.ki=0.2f;v.kd=0;return v;
}
inline const SpeedConfig& tunePlacementController() {
 static const SpeedConfig c=makeTunePlacementController();
 return c;
}
inline bool validSpeedModel(const SpeedConfig& c) {
 return isfinite(c.gain)&&c.gain>=.0001f&&c.gain<=100&&isfinite(c.tau_s)&&c.tau_s>0&&c.tau_s<=20&&isfinite(c.dead_s)&&c.dead_s>=0&&c.dead_s<=25;
}
inline bool validSpeedTuple(const SpeedConfig& c) {
 const bool absent=c.gain==0&&c.tau_s==0&&c.dead_s==0;
 return c.valid&&c.law==1&&c.model_origin<=3&&c.delay_origin<=1&&isfinite(c.kp)&&c.kp>0&&c.kp<=200&&isfinite(c.ki)&&c.ki>=0&&c.ki<=200&&isfinite(c.kd)&&c.kd>=0&&c.kd<=200&&(absent||validSpeedModel(c))&&c.open_us<=400&&c.close_us<=400;
}
// Tight integrating-process SIMC; only the common response time is increased for
// representability. No independently clipped/Frankenstein gain tuple.
inline bool synthesizeSpeedPid(SpeedConfig& c,uint16_t period_ms,float response_ratio=1) {
 if(!validSpeedModel(c)||!isfinite(response_ratio)||response_ratio<1||response_ratio>20||!period_ms)return false;
 const double k=c.gain,tau=c.tau_s,theta=c.dead_s+.0005*(double)period_ms;
 const double numeric=fmax((1+sqrt(1+200*k*tau))/(400*k),fmax(sqrt(1/(800*k)),tau/(200*k)));
 double A=fmax((1+response_ratio)*theta,numeric);
 // At most one binary32 rounding correction via a common time; no hidden epsilon acceptance.
 for(unsigned n=0;n<4;++n){
  c.kp=(float)((1+tau/(4*A))/(k*A));c.ki=(float)(1/(4*k*A*A));c.kd=(float)(tau/(k*A));c.valid=true;
  c.delay_origin=1;
  if(validSpeedTuple(c))return true;
  A=nextafterf((float)A,INFINITY);
 }
 return false;
}
class SpeedPid {
 bool have_=false;uint32_t last_=0;float measurement_=0,rate_=0,integral_=0;
 bool high_=false,current_have_=false;uint32_t current_t_=0,current_seq_=0;
 static float clip(float v,float vp,float vn){return fmaxf(-vn,fminf(vp,v));}
 void increment(float pd,double delta,float vp,float vn,bool open,bool close,uint8_t cap,bool high){
  if(!isfinite(pd)||!isfinite(delta)||!isfinite(integral_))return;
  double base=integral_,growth=delta;
  if(base*delta<0){const double w=copysign(fmin(fabs(base),fabs(delta)),delta);base+=w;growth-=w;}
  // Ordinary Ki unwind in full, even above a newly lowered cap or under high current.
  const float before=(float)base;integral_=before;
  if(growth==0||high)return;
  const int sign=growth>0?1:-1;const double r=sign*(double)pd,vs=sign>0?vp:vn,vo=sign>0?vn:vp;
  double share=0;
  if(cap){if(r<0)share=fmin(cap*vo/100,-cap*r/(100+cap));else if(cap==100)share=vs;else share=fmin(cap*vs/100,cap*r/(100-cap));}
  double limit=fmin(share,fmax(0,vs-r));
  if((sign>0&&!open)||(sign<0&&!close))limit=fmin(limit,fmax(0,-r));
  const double h=fmin(fabs(growth),fmax(0,limit-fabs(base)));
  if(h<=0)return;
  const float candidate=(float)(base+sign*h);
  // Float32 request is the real denominator. Bound only new growth; never clip earned I.
  auto allowed=[&](float v){const float request=clip(pd+v,vp,vn);return 100.0*(double)fabsf(v)<=cap*(double)fabsf(request)&&sign*(double)(pd+v)<=vs;};
  if(allowed(candidate)){integral_=candidate;return;}
  // Monotone search over representable magnitudes, bounded by 32 comparisons.
  uint32_t lo=0,hi=0;float mag=fabsf(before),end=fabsf(candidate);memcpy(&lo,&mag,4);memcpy(&hi,&end,4);
  while(lo<hi){const uint32_t mid=lo+(hi-lo+1)/2;float f;memcpy(&f,&mid,4);if(allowed(sign*f))lo=mid;else hi=mid-1;}
  float f;memcpy(&f,&lo,4);if(f>fabsf(before))integral_=sign*f;
 }
 public:
 void reset(){have_=false;last_=0;measurement_=rate_=integral_=0;high_=false;current_have_=false;current_t_=current_seq_=0;}
 void suspend(){have_=false;last_=0;rate_=0;high_=false;}
 float integral()const{return integral_;}float derivative()const{return rate_;}
 float step(const SpeedConfig& c,float target,float measured,uint32_t now,float vp,float vn,bool open,bool close,bool admitted,float band,uint8_t cap=100,const CurrentSample* cells=nullptr,uint8_t head=0,uint8_t count=0,const Settings* settings=nullptr,const float* decision_ma=nullptr,bool prefix_unknown=false){
  if(!validSpeedTuple(c)||!isfinite(target)||!isfinite(measured)||!isfinite(vp)||!isfinite(vn)||vp<0||vn<0||cap>100)return 0;
  const uint32_t elapsed=now-last_;if(have_&&elapsed==0)return clip(c.kp*(target-measured)+integral_-c.kd*rate_,vp,vn);
  if(!admitted){suspend();return 0;}
  if(have_&&elapsed>kSpdGapMs){have_=false;rate_=0;}
  const uint32_t begin=have_?last_:now;const float dt=have_?elapsed*.001f:0;
  if(have_){const float raw=(measured-measurement_)/dt,filter=fmaxf(.25f,c.dead_s*.5f);rate_+=dt/(filter+dt)*(raw-rate_);}
  const float error=target-measured,pd=c.kp*error-c.kd*rate_;
  const double slope=fabsf(error)>band?(double)c.ki*error*.001:0;
  uint32_t cursor=begin;
  auto integrate=[&](uint32_t end){
   if((int32_t)(end-cursor)<=0)return;
   if(prefix_unknown){increment(pd,slope*(end-cursor),vp,vn,open,close,cap,true);cursor=end;return;}
   uint32_t split=current_t_+100;
   if(high_&&(int32_t)(split-cursor)>0&&(int32_t)(end-split)>0){increment(pd,slope*(split-cursor),vp,vn,open,close,cap,true);cursor=split;}
   const bool high=high_&&(int32_t)(cursor-current_t_)>=0&&(uint32_t)(cursor-current_t_)<100;
   increment(pd,slope*(end-cursor),vp,vn,open,close,cap,high);cursor=end;
  };
  if(cells&&settings)for(unsigned i=0;i<count;++i){const CurrentSample& cell=cells[(head+i)%32];
   if((int32_t)(cell.t_ms-now)>0)break;
   if(current_have_&&(int32_t)(cell.seq-current_seq_)<=0)continue;
   if((int32_t)(cell.t_ms-cursor)>0)integrate(cell.t_ms);
   current_seq_=cell.seq;current_t_=cell.t_ms;current_have_=true;prefix_unknown=false;
   // Latest owner contract: fresh threshold current blocks growth in ACTIVE CONTROL,
   // including duty OFF. Drive provenance is separately required for reversal.
   const float ma=decision_ma?decision_ma[(head+i)%32]:NAN;
   high_=!isfinite(ma)||ma>=settings->trip_ma;
  }
  integrate(now);measurement_=measured;last_=now;have_=true;
  const float wanted=clip(pd+integral_,vp,vn);
  if((wanted>0&&!open)||(wanted<0&&!close)||fabsf(error)<=band)return 0;
  return isfinite(wanted)?wanted:0;
 }
};
// R14 read-only finite-input evaluation snapshot. Fields above `lvl` were not reached (unset, 0).
// lvl: 1 post-neutral counts/span, 2 end windows, 3 amplitude+stability, 4 descriptive applied-start crossings,
// 5 finite-input tau/dead, 6 residuals + sub-grid null-family resolution, 7 gains.
// stage: first failing check (FitStage), kFitOk if every check passed.
enum FitStage : uint8_t { kFitOk = 0, kFitCount, kFitSpan, kFitPulse, kFitWindow, kFitAmp, kFitStable, kFitCross, kFitRange, kFitRms, kFitPid, kFitFast, kFitPending, kFitConsistency };
struct LagFitDiag {
 uint8_t lvl=0,stage=0;uint16_t n=0,ne=0,nb=0;
 uint16_t offered=0,accepted=0,rej_pre=0,rej_window=0,rej_gap=0,rej_full=0,rej_nan=0;
 float t_last=0,pulse=0,base=0,noise=0,end=0,earlier=0,amp=0,amp_gate=0,stab=0,stab_gate=0;
 float t28=-1,t63=-1,tau=0,dead=0,t_need=0,rms=0,rms_gate=0,gain=0;
 float train_rms=0,held_rms=0,null_rms=0,null_held_rms=0,resolution=0;
 uint16_t nt=0,nh=0;
 float consistency_delta=0,consistency_gate=0,consistency_start=0;
 uint16_t consistency_early=0,consistency_late=0;
 // R22G (speed mode) decision and capture evidence, separate from the fit/fitq contracts above (their unset-on-refusal fields stay
 // unset): why = the conjuncts that refused (1 overall RMS, 2 train-window RMS, 4 held-window RMS, 8 tail RMS / no tail rows;
 // 16 lag <= null bound, 32 train excess <= resolution^2, 64 held excess <= resolution^2, 128 train MSE ratio <= 1.5, 256 held
 // MSE ratio <= 1.5), their operands, fin = this completed refusal is the acquisition's decision; capture: fine_ms = admission
 // spacing of the fine window (0 = the legacy 100 ms grid), fine = rows admitted below 100 ms spacing, miss = offers that came
 // more than 1.5 nominal periods after the previous offer (missing sensor data, not thinning), gmax = the longest offer interval.
 uint16_t why=0;uint8_t fin=0,fine_ms=0;uint16_t fine=0,miss=0,gmax=0;
 float q_train=0,q_held=0,q_tail=0;
};
// R22 speed-mode measured basis. When on, the caller passes the measured single-sample decision bound
// (t quantile x detrended SD incl. sensor resolution, see pc_rate.h NoiseModel::unit) as `noise`, so every
// noise-relative gate below is scaled by a statistically defined unit instead of a sample range, and the amplitude
// gate is the quantifiable-transient level kq x unit: the identifier's lowest crossing level is 10 % (t10), which is
// a real signal crossing only when 0.1 A exceeds the single-sample decision noise, i.e. A >= 10 x unit (= kq x unit,
// the IUPAC 10 % quantification convention). No absolute mmH2O floor. Time mode keeps the legacy gates unchanged.
#define PC_R22G_FIT_CAPTURE 1   // R22G: speed-mode native-cadence fine admission, one decision per acquisition, conjunct evidence (fitr)
struct ProbeModel { bool valid=false; float gain=0, tau_s=0, dead_s=0; };
class LagIdentifier {
 private:
  float amplitude_factor_=10;
 Qualification* qual_=nullptr;void (*work_hook_)(void*,int)=nullptr;void* work_ctx_=nullptr;
 struct WorkScope {
  const LagIdentifier& id;QualTag tag;uint32_t t;
  WorkScope(const LagIdentifier& x,QualTag k):id(x),tag(k),t(x.qual_?x.qual_->now():0){if(id.work_hook_)id.work_hook_(id.work_ctx_,10+(int)tag);}
  ~WorkScope(){if(id.work_hook_)id.work_hook_(id.work_ctx_,20+(int)tag);if(id.qual_)id.qual_->record(tag,t);}
 };
 // 100 ms admission, at most 3010 ms applied + 61000 ms post-neutral.
 // 641 rows cover floor(64010/100); trace storage is independent and unchanged.
 float y_[641];
 struct Times {uint16_t ms[641];float operator[](unsigned i)const{return ms[i]*.001f;}} t_;
 int n_=0;float base_=0,noise_=0,pulse_=0;
 uint32_t start_=0,last_=0,neutral_=0;bool complete_=false;
 uint16_t offered_=0,accepted_=0,rej_pre_=0,rej_window_=0,rej_gap_=0,rej_full_=0,rej_nan_=0;
 // R22G (speed mode only; fine_ms_ 0 keeps every legacy behaviour): the native-cadence fine window and the acquisition decision
 static const uint32_t kFineAfterMs=2000;   // fine window: the applied rectangle and 2 s after neutral (see add())
 uint8_t fine_ms_=0;float period_ms_=0;bool once_=true;   // once_: exploration switch of the decision rule (tests only)
 uint16_t fine_n_=0,miss_=0,gmax_=0;uint32_t prev_offer_=0;bool have_offer_=false,final_=false,decided_=false;
 struct Search {
  LagFitDiag d;int n=0,j=0,jb=0,je=0,candidate=0,phase=0,round=0;bool active=false,ok=false,final=false,decision=false;
  float delta=0,lo=0,hi=0,cross=0,T=0;
  float tau=0,dead=0,ss=0,held=0;int nt=0,nh=0;
  float best=1e30f,bestheld=1e30f,bt=0,bd=0,fast=1e30f,fastheld=1e30f,ft=0,fd=0;
  float ct=0,cd=0,dt=0,dd=0; // fixed centre of each refinement round
 } work_;
 LagFitDiag cached_;ProbeModel candidate_;bool cached_ok_=false;int next_n_=0;
 static void sat(uint16_t& v){if(v<0xffffu)++v;}
 static float response(float x,float tau,float T){
  if(x<=0)return 0;
  if(tau<=0)return fminf(1,x/T);
  if(x<=T)return (x+tau*expm1f(-x/tau))/T;
  return 1-(tau/T)*(-expm1f(-T/tau))*expf(-(x-T)/tau);
 }
 // R17C: separated residual-window contrast, not a pressure-return or rate oracle.
 // Prefer a >=95% modelled response; for long tau use the latter half of the
 // available response. Predict remaining settling, normalized to the same final
 // one-second endpoint used by prepare(). Raw samples/model coefficients stay intact.
 // Bounded peak-to-peak noise bounds a difference of window means without an
 // independence/white-noise assumption. Retain the existing 2%-amplitude model floor.
 struct Consistency {
  float start,last,early=0,late=0,fe=0,fl=0;unsigned ne=0,nl=0;
  Consistency(float end,float tau,float dead,float T):
   start(fminf(T+dead+3*tau,(T+dead+end)*.5f)),last(end){}
  void add(float t,float y,float f){
   if(t>=start&&t<start+1){early+=y;fe+=f;++ne;}
   if(t>=last-1){late+=y;fl+=f;++nl;}
  }
  bool check(float delta,float noise,LagFitDiag* d=nullptr)const{
   const float gate=fmaxf(noise,fabsf(delta)*.02f);
   float contrast=0;
   bool coverage=last-start>=3&&ne>=5&&nl>=5&&fl>0;
   if(coverage)contrast=(late/nl-early/ne)-delta*(fl/nl-fe/ne)/(fl/nl);
   if(d){d->consistency_delta=contrast;d->consistency_gate=gate;d->consistency_start=start;d->consistency_early=(uint16_t)ne;d->consistency_late=(uint16_t)nl;}
   return coverage&&isfinite(contrast)&&fabsf(contrast)<=gate;
  }
 };
 void dataDiag(LagFitDiag& d,int count)const{
  d=LagFitDiag();d.offered=offered_;d.accepted=accepted_;d.rej_pre=rej_pre_;d.rej_window=rej_window_;
  d.rej_gap=rej_gap_;d.rej_full=rej_full_;d.rej_nan=rej_nan_;d.n=(uint16_t)count;
  d.fine_ms=fine_ms_;d.fine=fine_n_;d.miss=miss_;d.gmax=gmax_;
  d.base=base_;d.noise=noise_;d.pulse=pulse_;d.lvl=1;if(count)d.t_last=t_[count-1];
 }
 bool prepare(Search& w)const{
   WorkScope measured(*this,qPrepare);
  w=Search();w.n=n_;dataDiag(w.d,w.n);LagFitDiag& d=w.d;
  int post=0;float postspan=0;
  for(int j=0;j<w.n;++j)if((int32_t)((start_+t_.ms[j])-neutral_)>0){++post;postspan=t_[j]-(neutral_-start_)*.001f;}
  if(post<80){d.stage=kFitCount;return false;}
  if(postspan<8){d.stage=kFitSpan;return false;}
  if(!complete_||!isfinite(pulse_)||pulse_<=0||pulse_>3010||!isfinite(base_)||!isfinite(noise_)||noise_<0){d.stage=kFitPulse;return false;}
  w.T=pulse_*.001f;
  float end=0,earlier=0;int ne=0,nb=0;
  for(int j=0;j<w.n;++j){if(t_[j]>=t_[w.n-1]-1){end+=y_[j];++ne;}else if(t_[j]>=t_[w.n-1]-2){earlier+=y_[j];++nb;}}
  d.lvl=2;d.ne=(uint16_t)ne;d.nb=(uint16_t)nb;
  if(ne<5||nb<5){d.stage=kFitWindow;return false;}
  end/=ne;earlier/=nb;w.delta=end-base_;
  d.lvl=3;d.end=end;d.earlier=earlier;d.amp=fabsf(w.delta);d.amp_gate=amplitude_factor_*noise_;
  d.stab=fabsf(end-earlier);d.stab_gate=fmaxf(noise_*2,d.amp*.02f);
  if(d.amp<d.amp_gate){d.stage=kFitAmp;return false;}
  if(d.stab>d.stab_gate){d.stage=kFitStable;return false;}
  float t10=-1,t95=-1,previous=0,pt=0;w.cross=-1;
  for(int j=0;j<w.n;++j){
   float q=(y_[j]-base_)/w.delta;
   if(t10<0&&q>=.1f)t10=t_[j];
   if(d.t28<0&&q>=.283f)d.t28=t_[j];
   if(d.t63<0&&q>=.632f){d.t63=t_[j];w.cross=q>previous?pt+(t_[j]-pt)*(.632f-previous)/(q-previous):t_[j];}
   if(t95<0&&q>=.95f)t95=t_[j];
   previous=q;pt=t_[j];
  }
  d.lvl=4;
  if(t10<0||t95<0||w.cross<0){d.stage=kFitCross;return false;}
  // Plateau rows cannot dominate model selection. Both interleaved sets must independently resolve the transient.
  w.lo=fmaxf(0,t10-fmaxf(1,w.T));w.hi=t95+fmaxf(1,(t95-t10)*.2f);
  // R22G speed mode: each candidate visits only the transient-window rows (the only rows it scores; same result). The fine capture
  // adds rows, and a search over every snapshot row would take longer to complete and to reach its live revalidation.
  w.jb=0;w.je=w.n;
  if(fine_ms_){while(w.jb<w.n&&t_[w.jb]<w.lo)++w.jb;w.je=w.jb;while(w.je<w.n&&t_[w.je]<=w.hi)++w.je;if(w.je==w.jb){w.jb=0;w.je=w.n;}}
  w.active=true;d.stage=kFitPending;return true;
 }
 static float coarseTau(int i){
  static const float values[]={0,.05f,.1f,.2f,.29f,.3f,.4f,.6f,.8f,1,1.5f,2,3,4,6,8,12,16,20,26};
  return values[i];
 }
 void select(Search& w)const{
  if(w.phase==0){
   w.tau=coarseTau(w.candidate/9);
   // Invert the finite-input 63.2% response, rather than adding a pulse width to a step crossing.
   float a=0,b=w.T+2*w.tau+1;
   for(int k=0;k<16;++k){float mid=(a+b)*.5f;if(response(mid,w.tau,w.T)<.632f)a=mid;else b=mid;}
   static const float offsets[]={-1,-.5f,-.2f,-.1f,0,.1f,.2f,.5f,1};
   w.dead=fmaxf(0,w.cross-(a+b)*.5f+offsets[w.candidate%9]*(1+w.tau*.1f));
  }else{
   w.tau=fmaxf(0,w.ct+(w.candidate/3-1)*w.dt);
   if(w.phase==2)w.tau=fminf(.05f,w.tau);
   w.dead=fmaxf(0,w.cd+(w.candidate%3-1)*w.dd);
  }
  w.j=w.jb;w.ss=w.held=0;w.nt=w.nh=0;
 }
 void refine(Search& w,int phase)const{
  w.phase=phase;w.candidate=0;
  w.ct=phase==1?w.bt:w.ft;w.cd=phase==1?w.bd:w.fd;
  w.dt=fmaxf(.1f,w.ct*.35f)*powf(.4f,(float)w.round);
  w.dd=fmaxf(.1f,w.ct*.25f)*powf(.4f,(float)w.round);select(w);
 }
 void score(Search& w)const{
  if(w.nt>=4&&w.nh>=4){
   float e=w.ss/w.nt,h=w.held/w.nh;
   if(e<w.best){w.best=e;w.bestheld=h;w.bt=w.tau;w.bd=w.dead;}
   if(w.tau<=.05f&&e<w.fast){w.fast=e;w.fastheld=h;w.ft=w.tau;w.fd=w.dead;}
  }
 }
 bool advance(Search& w,unsigned budget)const{
   WorkScope measured(*this,qSlice);
  // One budget token visits one immutable snapshot row (including non-transient rows).
  while(w.active&&budget){
   int j=w.j++;--budget;
   if(t_[j]>=w.lo&&t_[j]<=w.hi){float e=y_[j]-base_-w.delta*response(t_[j]-w.dead,w.tau,w.T);if(j&1){w.held+=e*e;++w.nh;}else{w.ss+=e*e;++w.nt;}}
   if(w.j==w.je){
    score(w);++w.candidate;
    if(w.phase==0&&w.candidate==180){w.round=0;refine(w,1);}
    else if(w.phase>0&&w.candidate==9){
     if(++w.round<5)refine(w,w.phase);
     else if(w.phase==1){w.round=0;refine(w,2);}else{w.active=false;finish(w);}
    }else select(w);
   }
  }
  return !w.active;
 }
 void finish(Search& w)const{
   WorkScope measured(*this,qCompletion);
  LagFitDiag& d=w.d;d.lvl=5;d.tau=w.bt;d.dead=w.bd;d.t_need=fmaxf(8,w.bd+3*w.bt);
  if(w.best>=1e29f){d.stage=kFitCross;return;}
  if(w.bt>20||w.bd>25||d.t_last-w.T<fmaxf(8,w.bd+3*w.bt)){d.stage=kFitRange;return;}
  d.lvl=6;d.rms_gate=fmaxf(noise_*2,d.amp*.1f);
  w.decision=w.hi<=d.t_last;   // R22G: this completed search judged the whole transient window
  float tail=0;int count=0;float all=0;
  Consistency consistency(d.t_last,w.bt,w.bd,w.T);
  for(int j=0;j<w.n;++j){float f=response(t_[j]-w.bd,w.bt,w.T);float e=y_[j]-base_-w.delta*f;all+=e*e;consistency.add(t_[j],y_[j],f);if(t_[j]>=d.t_last-2){tail+=e*e;++count;}}
  d.rms=sqrtf(all/w.n);
  d.q_train=sqrtf(w.best);d.q_held=sqrtf(w.bestheld);d.q_tail=count?sqrtf(tail/count):0;
  d.why=(uint16_t)((d.rms>d.rms_gate?1:0)|(d.q_train>d.rms_gate?2:0)|(d.q_held>d.rms_gate?4:0)|(!count||d.q_tail>d.rms_gate?8:0));
  if(d.why){
   d.stage=kFitRms;
   // R22G: one transient test per observation: a window-partition refusal (window inside the data) is not re-tested (see step())
   w.final=once_&&fine_ms_&&!(d.why&9)&&w.decision;return;
  }
  // R15: resolve an actual lag against an optimized <=50 ms (sub-admission-grid)
  // null family, NOT against every previously unsupported sub-.3 s model.
  // Still refuse lag-free, aliased and indistinguishable transients. Never clamp tau.
  // Noise is baseline peak-to-peak. Compare excess MSE against half-range squared / independent partition support,
  // with a 1%-of-amplitude floor; both partitions must also improve by 1.5x. This is an observability test, not a confidence claim.
  const float resolution=fmaxf(noise_*.5f/sqrtf((float)(w.nt<w.nh?w.nt:w.nh)),d.amp*.01f),r2=resolution*resolution;
  d.train_rms=sqrtf(w.best);d.held_rms=sqrtf(w.bestheld);d.null_rms=sqrtf(w.fast);d.null_held_rms=sqrtf(w.fastheld);d.resolution=resolution;d.nt=(uint16_t)w.nt;d.nh=(uint16_t)w.nh;
  d.why=(uint16_t)((w.bt<=.05f?16:0)|(w.fast<=w.best+r2?32:0)|(w.fastheld<=w.bestheld+r2?64:0)|(w.fast<=w.best*1.5f?128:0)|(w.fastheld<=w.bestheld*1.5f?256:0));
  if(d.why){d.stage=kFitFast;w.final=once_&&fine_ms_&&w.decision;return;}
  if(!consistency.check(w.delta,noise_,&d)){d.stage=kFitConsistency;return;}
  ProbeModel c;makeModel(w,c);d.lvl=7;d.gain=c.gain;
  if(!isfinite(c.gain)||c.gain<.001f||c.gain>20){d.stage=kFitRange;return;}
  d.stage=kFitOk;w.ok=true;
 }
 static void makeModel(const Search& w,ProbeModel& c){
  c=ProbeModel();c.valid=true;c.gain=w.d.amp/w.d.pulse;c.tau_s=w.bt;c.dead_s=w.bd;
 }
 bool liveCompatible()const{
   WorkScope measured(*this,qLiveTail);
  // The snapshot prefix never changes. New captures must still support its endpoint and settled tail before a result may drive.
  Search live;if(!prepare(live))return false;
  if(fabsf(live.d.end-cached_.end)>fmaxf(noise_*2,cached_.amp*.02f))return false;
  float ss=0;int n=0;
  Consistency consistency(live.d.t_last,candidate_.tau_s,candidate_.dead_s,pulse_*.001f);
  for(int j=0;j<n_;++j)if((t_[j]>=consistency.start&&t_[j]<consistency.start+1)||t_[j]>=t_[n_-1]-2){float f=response(t_[j]-candidate_.dead_s,candidate_.tau_s,pulse_*.001f);consistency.add(t_[j],y_[j],f);if(t_[j]>=t_[n_-1]-2){float e=y_[j]-base_-(cached_.end-base_)*f;ss+=e*e;++n;}}
  return n>0&&sqrtf(ss/n)<=cached_.rms_gate&&consistency.check(live.d.end-base_,noise_);
 }
 public:
 static const unsigned kRowsPerTick=192;
 void setQualification(Qualification* q){qual_=q;}
 void setAmplitudeFactor(float kq){amplitude_factor_=kq;}
 void setWorkHook(void (*h)(void*,int),void* ctx){work_hook_=h;work_ctx_=ctx;}
 bool ready()const{return cached_ok_;} // cheap prior-completion predicate, no refit or live scan
 // Compatibility for standalone callers with an already completed finite interval ending at `now`.
 // No ideal-step fallback: even these samples are mapped onto the applied-start timebase.
 void begin(float base,float noise,float pulse,uint32_t now){
  uint32_t ms=isfinite(pulse)&&pulse>0&&pulse<=3010?(uint32_t)lroundf(pulse):0;
  beginApplied(base,noise,now-ms);neutral_=last_=now;pulse_=pulse;complete_=true;
 }
 void beginApplied(float base,float noise,uint32_t start){
  base_=base;noise_=noise;pulse_=0;start_=last_=neutral_=start;n_=0;complete_=false;
  offered_=accepted_=rej_pre_=rej_window_=rej_gap_=rej_full_=rej_nan_=0;
  fine_n_=miss_=gmax_=0;prev_offer_=0;have_offer_=false;final_=false;decided_=false;
  work_=Search();cached_=LagFitDiag();candidate_=ProbeModel();cached_ok_=false;next_n_=0;
 }
 // R22G speed mode: the measured sensor cadence (Hz, the quiet-reference noise model) sets the fine admission spacing to half
 // the nominal period (every native sample is admitted; duplicates or bursts closer than half a period are not); 0 = legacy grid.
 void setCadence(float hz){
  if(isfinite(hz)&&hz>0){period_ms_=1000.0f/hz;const float h=floorf(500.0f/hz);fine_ms_=(uint8_t)(h<1?1:(h>99?99:h));}
  else{period_ms_=0;fine_ms_=0;}
 }
 bool refusedFinal()const{return final_;}   // R22G: a completed transient-window refusal is this acquisition's decision
 bool endApplied(uint32_t neutral){
  uint32_t ms=neutral-start_;if(complete_||ms==0||ms>3010)return false;
  neutral_=neutral;pulse_=(float)ms;complete_=true;return true;
 }
 void cancel(){work_.active=false;cached_ok_=false;candidate_=ProbeModel();complete_=false;final_=false;decided_=false;}
 void expire(){work_.active=false;cached_ok_=false;candidate_=ProbeModel();}
 // Deadline control admission is current data, never the historical diagnostic cache.
 // prepare() is an O(capacity) scan only; it does not advance the nonlinear search.
 void admission(LagFitDiag* d)const{if(d){Search w;prepare(w);*d=w.d;}}
 // After the observation deadline only a result completed on an earlier tick may drive.
 bool completed(ProbeModel* out)const{if(!cached_ok_||!liveCompatible())return false;if(out)*out=candidate_;return true;}
 bool pending()const{return work_.active;}
 bool sample(unsigned i,float* y,uint32_t* stamp)const{if(i>=(unsigned)n_)return false;if(y)*y=y_[i];if(stamp)*stamp=start_+t_.ms[i];return true;}
 void add(float y,uint32_t now){
  sat(offered_);
  // R22G: offer cadence evidence (every fresh sample the caller offers): missing sensor data versus deliberate thinning
  if(have_offer_&&(int32_t)(now-prev_offer_)>0){const uint32_t g=now-prev_offer_;if(g>gmax_)gmax_=(uint16_t)(g<0xffffu?g:0xffffu);if(period_ms_>0&&(float)g>1.5f*period_ms_)sat(miss_);}
  if(!have_offer_||(int32_t)(now-prev_offer_)>0){prev_offer_=now;have_offer_=true;}
  if(!isfinite(y)){sat(rej_nan_);return;}
  if((int32_t)(now-start_)<=0||(int32_t)(now-last_)<=0){sat(rej_pre_);return;}
  if((complete_&&now-neutral_>61000&&(int32_t)(now-neutral_)>0)||(!complete_&&now-start_>3010)){sat(rej_window_);return;}
  // Legacy: a fixed 100 ms grid (641 rows = the 3010 ms + 61000 ms window). R22G speed mode: the applied rectangle and kFineAfterMs
  // after neutral at the native cadence (the transient window of a response whose 95 % crossing comes within 1 s of neutral ends
  // by then, hi = t95 + 1 s; slower transients keep >= 10 rows/s on the tail grid), then a tail spacing of at least 100 ms that the
  // rows still free can cover up to the end of the admission window, so the fixed capacity is never exceeded.
  uint32_t gap=100;
  if(fine_ms_){
   if(!complete_||(int32_t)(now-neutral_)<=(int32_t)kFineAfterMs)gap=fine_ms_;
   else{const uint32_t end=neutral_+61000;const uint32_t rest=(int32_t)(end-last_)>0?end-last_:0;const uint32_t left=n_<641?641u-(uint32_t)n_:0u;
    if(left){const uint32_t need=(rest+left-1)/left;if(need>gap)gap=need;}}   // spacing from the last row: `left` rows reach `end`
  }
  if(now-last_<gap){sat(rej_gap_);return;}
  if(n_>=641){sat(rej_full_);return;}
  y_[n_]=y;t_.ms[n_]=(uint16_t)(now-start_);++n_;last_=now;sat(accepted_);if(gap<100)sat(fine_n_);
 }
 bool fit(ProbeModel* out)const{return evaluate(out,nullptr);}
 // Synchronous bounded offline evaluator. NEVER called from Engine tick/diagnostics.
 bool evaluate(ProbeModel* out,LagFitDiag* d)const{
  Search w;if(prepare(w)){select(w);while(w.active)advance(w,kRowsPerTick);}
  if(d)*d=w.d;
  if(w.ok&&out)makeModel(w,*out);
  return w.ok;
 }
 // Real control path: bounded row work, no allocation, no actuation until a complete, revalidated result.
 bool step(ProbeModel* out){
  if(cached_ok_){if(liveCompatible()){if(out)*out=candidate_;return true;}cached_ok_=false;next_n_=0;}
  if(final_)return false;   // R22G: the acquisition's completed transient-window refusal stands (no repeated test on more tail rows)
  if(!work_.active){
   if(n_<next_n_)return false;
   if(!prepare(work_)){cached_=work_.d;next_n_=n_+10;return false;}
   select(work_);
  }
  if(!advance(work_,kRowsPerTick))return false;
  cached_=work_.d;cached_ok_=work_.ok;next_n_=n_+10;
  // R22G: one transient test per observation (a policy, review R22G-F2): the FIRST judgement of the whole transient window decides.
  // A refusal there by the lag test or the window partitions is final; more tail could move the end level and the window, but the
  // same transient is not re-tested until a pass. A later judgement after an earlier pass failed its live revalidation is not final.
  if(work_.decision&&!decided_){decided_=true;final_=!work_.ok&&work_.final;cached_.fin=final_;}
  if(cached_ok_){makeModel(work_,candidate_);if(liveCompatible()){if(out)*out=candidate_;return true;}cached_ok_=false;}
  return false;
 }
 // Explicit snapshot semantics: completed evaluation operands, or cheap current admission refusal/pending, not a hidden refit.
 void diagnostic(LagFitDiag* d)const{
  if(!d)return;
  if(work_.active){*d=work_.d;return;}
  if(cached_.lvl){*d=cached_;return;}
  Search w;prepare(w);*d=w.d;
 }
};
} // namespace pc
