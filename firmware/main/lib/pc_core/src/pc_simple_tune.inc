// Supervised Tune path. Search rectangles never enter the coefficient fitter.
void Engine::simpleStage(SimpleStage stage,uint32_t now,TunePhase phase,const char* message){
  auto& a=simple_;a.stage=stage;a.since=now;a.win[0]=SimpleWindow();a.win[1]=SimpleWindow();
  // R19: no placement integral is carried into a new placement, return or any other stage.
  a.place_i=0;a.place_t=0;a.place_have=false;
  // R18: every repeated attempt owns a fresh quiet reference and raw trace, never a previous level.
  if(stage==SimpleReference&&a.returning)repClear(now);
  tune_.phase=phase;tune_.message=message;tune_phase_start_=now;tdEnter(now);
}
void Engine::repClear(uint32_t now){rep_t0_=now;rep_n_=0;rep_ovf_=false;}
void Engine::repRecord(uint32_t t,float mm){
  // Native acquisition time and value only; decimated to half a bin so the fixed buffer covers the
  // longest reference + <3000 ms rectangle + observation at any cadence. Overflow invalidates the attempt.
  if(rep_ovf_||(int32_t)(t-rep_t0_)<0)return;
  if(rep_n_&&elapsedMs(t,rep_t0_+rep_dt_[rep_n_-1])<kRepBinMs/2)return;
  if(rep_n_>=kRepRaw||t-rep_t0_>0xffffu){rep_ovf_=true;return;}
  rep_dt_[rep_n_]=(uint16_t)(t-rep_t0_);rep_y_[rep_n_]=mm;++rep_n_;
}
void Engine::repFinish(uint32_t now){
  auto& a=simple_;
  const int k=a.dir>0?0:1;const unsigned i=a.rep_n<kTdRepAttempts?a.rep_n:kTdRepAttempts-1;
  TdRepAttempt& r=td_.rep.att[i];
  // Edge: first native current sample attributable to this exact rectangle (epoch, stamp, direction,
  // width). End: the native lease end. The window is the same for every attempt of one direction.
  const uint32_t edge=a.first_drive,driven=elapsedMs(a.since,edge);
  const int32_t lo=-(int32_t)kRepPreMs,hi=(int32_t)(driven+kRepObserveMs),late_from=hi-(int32_t)kRepLateMs;
  uint16_t pre=0,post=0,late=0;double ls=0;
  for(unsigned j=0;j<rep_n_;++j){
    const int32_t d=(int32_t)(rep_t0_+rep_dt_[j]-edge);
    if(d<lo||d>=hi)continue;
    if(d<0){++pre;continue;}
    ++post;if(d>=late_from){++late;ls+=rep_y_[j];}
  }
  const float gate=fmaxf(a.noise,a.local_noise);
  const float resp=late?((float)(ls/late)-a.reference)*a.dir:NAN;
  uint8_t outcome=1;
  if(rep_ovf_||pre<5||late<5||!isfinite(resp)||!a.drive_seen||!driven||driven>=kAlignLadderCeilingMs)outcome=3;
  else if(resp<-gate)outcome=2;   // opposite to the commanded direction beyond the local noise: never averaged
  if(outcome==1){
    // Per attempt, mean of its own samples per bin minus its own reference, signed by direction;
    // then one equally weighted contribution per attempt to the direction's accumulator.
    int cur=-1;double sum=0;unsigned n=0;
    auto flush=[&](){if(cur>=0&&n){rep_sum_[k][cur]+=(float)(sum/n);if(rep_cnt_[k][cur]<255)++rep_cnt_[k][cur];}};
    for(unsigned j=0;j<rep_n_;++j){
      const int32_t d=(int32_t)(rep_t0_+rep_dt_[j]-edge);
      if(d<lo||d>=hi)continue;
      const int b=(int)((d-lo)/(int32_t)kRepBinMs);
      if(b>=(int)kRepBins)continue;
      if(b!=cur){flush();cur=b;sum=0;n=0;}
      sum+=(rep_y_[j]-a.reference)*a.dir;++n;
    }
    flush();
    rep_noise_[k]=fmaxf(rep_noise_[k],gate);rep_driven_[k]+=driven;
    if(td_.rep.usable[k]<255)++td_.rep.usable[k];
  }else if(outcome==2){if(td_.rep.wrong[k]<255)++td_.rep.wrong[k];}
  else if(td_.rep.invalid[k]<255)++td_.rep.invalid[k];
  r.outcome=outcome;r.driven_ms=(uint16_t)(driven<0xffffu?driven:0xffffu);r.edge_off_ms=(int16_t)(int32_t)(edge-pulse_start_);
  r.pre_n=pre;r.post_n=post;r.late_n=late;r.t_edge=edge;r.resp=resp;td_.rev++;
  ++a.rep_n;
  if(a.rep_n<kRepAttempts){
    // Alternate, then return with the factory P path to the requested level and rebaseline.
    a.dir=-a.dir;al_t0_=now;a.cycle=now;a.place_dir=0;a.debt=0;
    simpleStage(SimplePlace,now,TunePhase::Align,"공장 PI 제어: 시작 압력 복귀");return;
  }
  a.fit_k=0;a.rep_built=false;
  simpleStage(SimpleAverage,now,TunePhase::OpenObserve,"최소 펄스: 압력 응답 측정 및 PID 계산");
}
bool Engine::repWindow(int k,uint32_t from,uint32_t to,float* mean) const{
  const uint8_t n=td_.rep.usable[k];double sum=0;unsigned m=0;
  for(unsigned b=kRepPreBins;b<kRepBins;++b){
    const uint32_t off=(b-kRepPreBins)*kRepBinMs+kRepBinMs/2;
    if(off<from||off>=to||rep_cnt_[k][b]!=n)continue;
    sum+=rep_sum_[k][b]/n;++m;
  }
  if(!n||!m)return false;
  *mean=(float)(sum/m);return true;
}
bool Engine::repTrace(int k,uint32_t now){
  // One direction's averaged, reference-subtracted trace into the bounded identifier. Only bins every
  // usable attempt contributed to are used; nothing is interpolated, and absent bins stay absent.
  const uint8_t n=td_.rep.usable[k];if(!n)return false;
  const uint32_t T=(rep_driven_[k]+n/2u)/n;td_.rep.driven_ms[k]=(uint16_t)T;   // also the evidence window span
  if(n<2)return false;   // one trace is an observation, not a replicated averaged identification
  if(!repConsistent(k)){td_.rep.var_bad[k]=true;return false;}   // spread enters the quality gate, never averaged away
  float lo=INFINITY,hi=-INFINITY;
  for(unsigned b=0;b<kRepPreBins;++b)if(rep_cnt_[k][b]==n){const float v=rep_sum_[k][b]/n;lo=fminf(lo,v);hi=fmaxf(hi,v);}
  // Averaged pre-edge half-span; never below the independent-average bound of the single-attempt noise.
  float noise=fmaxf(1.0f/(256.0f*kPaPerMmH2O),rep_noise_[k]/sqrtf((float)n));
  if(hi>=lo)noise=fmaxf(noise,.5f*(hi-lo));
  td_.rep.noise[k]=noise;td_.rep.driven_ms[k]=(uint16_t)T;
  if(!T||T>=kAlignLadderCeilingMs)return false;
  identify_.beginApplied(0,noise,now);identify_.setCadence(1000.0f/kRepBinMs);
  bool ended=false;uint16_t rows=0;
  for(unsigned b=kRepPreBins;b<kRepBins;++b){
    if(rep_cnt_[k][b]!=n)continue;
    const uint32_t off=(b-kRepPreBins)*kRepBinMs+kRepBinMs/2;
    if(!ended&&off>T){if(!identify_.endApplied(now+T))return false;ended=true;}
    identify_.add(rep_sum_[k][b]/n,now+off);++rows;
  }
  if(!ended&&!identify_.endApplied(now+T))return false;
  td_.rep.bins[k]=rows;
  return true;
}
bool Engine::repConsistent(int k){
  // Between-repeat spread of the same-sign late responses, normalised by each repeat's own delivered
  // (attributable) span so a few ms of edge jitter is not read as variability. Each response is a late mean
  // minus a reference mean, each bounded by that repeat's measured half-span noise, so two noise-only
  // repeats can differ by at most 4 noise / their span. Anything larger is real between-repeat variability.
  float gmin=INFINITY,gmax=-INFINITY;uint32_t dmin=0xffffffffu,dsum=0;unsigned m=0;
  for(unsigned i=0;i<kTdRepAttempts&&i<td_.rep.n;++i){
    const TdRepAttempt& r=td_.rep.att[i];
    if(r.outcome!=1||(r.dir>0?0:1)!=k||!r.driven_ms)continue;
    const float g=r.resp/r.driven_ms;gmin=fminf(gmin,g);gmax=fmaxf(gmax,g);
    if(r.driven_ms<dmin)dmin=r.driven_ms;dsum+=r.driven_ms;++m;
  }
  if(m<2||!(rep_noise_[k]>0))return false;
  const float mean_ms=(float)dsum/m,spread=gmax-gmin,gate=4*rep_noise_[k]/dmin;
  td_.rep.spread[k]=spread*mean_ms;td_.rep.spread_gate[k]=gate*mean_ms;
  return isfinite(spread)&&spread<=gate;
}
float Engine::repEvidence(int k){
  // Diagnostic evidence ratio of one direction, in units of its single-attempt detection scale. A direction
  // without a usable attempt, or without complete late windows, is unknown and counts as the full shrink.
  const uint32_t T=td_.rep.driven_ms[k],end=T+kRepObserveMs;
  float e=NAN,b=NAN;
  const bool have=td_.rep.usable[k]&&rep_noise_[k]>0&&repWindow(k,end-kRepLateMs,end,&e)&&repWindow(k,end-2*kRepLateMs,end-kRepLateMs,&b);
  td_.rep.end[k]=e;td_.rep.earlier[k]=b;
  if(!have)return 1;
  const float v=(fabsf(e)+fabsf(e-b))/(10*rep_noise_[k]);
  return isfinite(v)?clampf(v,0,1):1;
}
void Engine::simplePressure(const PressureSample& p,uint32_t now){
  if(!tune_active_||simple_.stage==SimpleOff)return;
  auto& a=simple_;
  float pa;
  const int32_t dt=(int32_t)(p.t_ms-p_.t_ms);
  if(!p_have_||p.seq!=p_.seq+1u||dt<=0||dt>(int32_t)kPressureFreshMs||
     (int32_t)(now-p.t_ms)<0||sampleAge(now,p.t_ms)>kPressureFreshMs||
     p.atm_valid!=tune_atm_||!zeroOk(p)||!gaugeOf(p,&pa)){a.pressure_bad=true;return;}
  if((int32_t)(p.t_ms-a.since)<=0||a.pressure_bad)return;
  const float mm=pa/kPaPerMmH2O;
  if(a.returning&&a.rep_n<kRepAttempts&&(a.stage==SimpleReference||a.stage==SimpleFitDrive||a.stage==SimpleFitObserve))repRecord(p.t_ms,mm);
  if(a.stage==SimplePlace)placeIntegrate(p.t_ms,tune_.target-mm);
  if(a.stage==SimplePlace||a.stage==SimpleSearchDrive||a.stage==SimpleFitDrive||a.stage==SimpleFitObserve||a.stage==SimpleAverage)return;
  const uint32_t age=elapsedMs(p.t_ms,a.since);
  if(a.stage==SimpleSearchObserve&&age<=1000)return;
  if(age>(a.stage==SimpleSearchObserve?2000u:1000u))return;
  const unsigned i=age>(a.stage==SimpleSearchObserve?1500u:500u)?1:0;
  auto& w=a.win[i];w.sum+=mm;w.lo=fminf(w.lo,mm);w.hi=fmaxf(w.hi,mm);
  if(!w.n)w.first=p.t_ms;
  w.last=p.t_ms;++w.n;
}
void Engine::placeIntegrate(uint32_t t,float error){
  // R19: integrate the placement error only over the actual elapsed time between consecutive fresh samples
  // accepted above (sequence-contiguous, <= kPressureFreshMs apart), in seconds. The integral acts only toward
  // the current error: it restarts at a target crossing, never grows while the request is at the configured
  // width bound (conditional integration) and is clamped to that bound / Ki, so it is always finite.
  auto& a=simple_;
  const SpeedConfig& c=tunePlacementController();
  const float maximum=(float)pressurePwmMax(s_);
  if(!isfinite(error)||!(c.ki>0)||!(maximum>0)){a.place_i=0;a.place_have=false;return;}
  if(a.place_i*error<0)a.place_i=0;
  if(a.place_have){
    const uint32_t dt=t-a.place_t;
    if(dt&&dt<=kPressureFreshMs&&c.kp*fabsf(error)+c.ki*fabsf(a.place_i)<maximum)a.place_i+=error*(float)dt*.001f;
  }
  const float bound=maximum/c.ki;
  a.place_i=isfinite(a.place_i)?clampf(a.place_i,-bound,bound):0;
  a.place_t=t;a.place_have=true;
}
void Engine::simpleCurrent(const CurrentSample& c,uint32_t now){
  auto& a=simple_;
  if(!tune_active_||(a.stage!=SimpleSearchDrive&&a.stage!=SimpleFitDrive)||!tune_leased_||
     (int32_t)(c.t_ms-pulse_start_)<=0||(int32_t)(c.t_ms-tune_lease_end_)>=0)return;
  if(!c_have_||c.seq!=c_.seq+1u||(int32_t)(c.t_ms-c_.t_ms)<=0||elapsedMs(c.t_ms,c_.t_ms)>=kFeFreshMs){a.current_gap=true;return;}
  if(currentQualOf(c,s_)!=CurrentQual::Zeroed||sampleAge(now,c.t_ms)>=kFeFreshMs||!c.native_drive_live||
     !c.native_epoch_bound||c.native_epoch!=command_epoch_||c.drive_dir!=a.dir||c.drive_us!=pulseUs(a.dir>0?Dir::Open:Dir::Close)||
     c.native_stamp!=act_.nativeStamp())return;
  if(!a.drive_seen){a.drive_seen=true;a.first_drive=c.t_ms;a.stamp=c.native_stamp;}
  else if(a.stamp!=c.native_stamp||elapsedMs(c.t_ms,a.last_drive)>=kFeFreshMs)a.current_gap=true;
  a.last_drive=c.t_ms;
}
void Engine::simpleReview(uint32_t now,uint8_t code,const char* message){
  tune_.limited=true;tune_.quality|=kTqLimited|kTqStageEnded;
  if(td_.rec){td_.warn_code=code;td_.warn_msg=message;}
  SpeedConfig c;uint8_t off=0;uint16_t quality=0;
  const bool average=simple_.stage==SimpleAverage;
  // A shared PID may assume a direction only without contrary evidence: two or more wrong-sign repeats in
  // either direction, any wrong-sign repeat in a direction without its own model, or between-repeat spread
  // above its noise bound all leave the low-confidence PID (R21) instead. Measured provenance is kept as is.
  uint8_t contrary=0;
  if(average)for(int k=0;k<2;++k){
    if(td_.rep.wrong[k]>=2||(td_.rep.prov[k]!=1&&td_.rep.wrong[k]))contrary=contrary?contrary:2;
    else if(td_.rep.var_bad[k])contrary=contrary?contrary:3;
  }
  if(!contrary&&rateSynthLimited(&c,&quality,&off)){
    tune_.spd_candidate=c;tune_.coeff_src=kMsPartial;tune_.quality|=quality;tune_.off_src=off;
    if(td_.rec){td_.spd.cand=c;td_.spd.off_src=off;td_.spd.result=3;}
    for(int k=0;k<2;++k){
      td_.rep.assumed[k]=td_.rep.prov[k]!=1;td_.rep.evidence[k]=repEvidence(k);
      if(td_.rep.prov[k]!=1)td_.rep.prov[k]=td_.rep.usable[k]?2:0;
    }
    td_.rep.result=1;
    message=td_.rep.prov[0]==1&&td_.rep.prov[1]==1?"실측 펄스 PID (제한 모델): 검토 후 저장":"실측 펄스 PID (대칭 가정, 제한 모델): 검토 후 저장";
  }else if(average||simple_.exhausted){
    // R21: no validated per-direction model (contrary/spread evidence, failed fit, or a clean search to the ceiling).
    // The R16..R20 numeric P-only fallback is removed; the proposal is a real, bounded, low-confidence PID derived
    // from what this run observed (simpleLowConfidencePid). It is never applied or saved by itself.
    for(int k=0;k<2;++k){
      td_.rep.evidence[k]=repEvidence(k);
      if(td_.rep.prov[k]!=1)td_.rep.prov[k]=td_.rep.usable[k]?2:0;
    }
    td_.rep.why=simple_.exhausted?4:contrary?contrary:1;
    if(!simpleLowConfidencePid(&c)){td_.rep.result=0;tune_skip_best_=true;finishTune(false,message,now,code);return;}
    td_.rep.result=2;
    tune_.spd_candidate=c;tune_.coeff_src=kMsPartial;tune_.low_confidence=true;tune_.off_src=0;
    tune_.quality|=kTqNoModel|kTqOffsetAssumed;
    if(td_.low.gain_src[0]!=1||td_.low.gain_src[1]!=1)tune_.quality|=kTqDirUnmeasured;
    td_.low_confidence=true;
    if(td_.rec){td_.spd.cand=c;td_.spd.off_src=0;td_.spd.result=3;}
    message="추정 PID (약한 응답 또는 가정 모델): 검토 후 저장";
  }else{
    finishTune(false,message,now,code);return;
  }
  finishTune(true,message,now,code);
}
bool Engine::simpleLowConfidencePid(SpeedConfig* out){
  // R21 low-confidence PID. Plant class as R21A (pc_pid.h): command offset u -> pressure is integrating,
  // y' = k u (lag tau, delay theta). Every number below is either measured by THIS run or an explicit upper bound /
  // assumption recorded in td_.low; none of it is stored as a model (gain/tau/dead stay the model-absent zeros).
  //  gain k [mm/(s*us)], per direction from its own evidence, response divided by (drive span * offset):
  //   averaged usable repeats: mean late response, but never less than the single-attempt detection gate 10*noise
  //     (a weak response is not evidence of a small gain; the gate is the largest response it could hide);
  //   wrong-sign repeats only: their mean magnitude or the gate (never treated as a measured gain of that direction);
  //   search rungs without a response: the gate over the longest delivered rung (no response >= gate => k below it).
  //  The LARGEST direction gain is used: it gives the smaller Kp and Kd (robust side of the bound for P and D; see the
  //   robustness claim below for I).
  //  timing: the lag/delay of a direction's own fitted model (prov 1; the shared PID is still not validated), else assumed from the search observation
  //   (a qualifying response had settled within the 1 s window: tau = dead = 0.5 s; no response: 2 s window, 1 s each).
  //  tuning: the same tight integrating-process SIMC rule as synthesizeSpeedPid (Kp = (1 + tau/4A)/(kA), Ki = 1/(4kA^2),
  //   Kd = tau/(kA)) at one common response time A = max((1+rr)(theta + period/2), A_cap), rr = settings response_ratio. A_cap makes Kp equal a ceiling
  //   that this run itself supports: the Kp of the Tune placement PI (tunePlacementController, 1 us/mm), which moved and
  //   held this plant at the requested level before every search/repeat of this run, shrunk by the run's own evidence
  //   ratio as the R16..R20 fallback did (ceiling = Kp_place / (1 + ratio), ratio = max repEvidence in [0,1], 1 = unknown).
  //   A_cap only slows all three terms together (no separately clipped term), so Ti = 4A and Td ~ tau stay consistent.
  //  robustness claim, stated exactly: with k the largest (upper-bound) gain, the delay phase margin is designed at that
  //   bound; for any smaller true gain the loop remains stable (integrator + PI) but its damping falls as sqrt(k_true/k),
  //   and the integral time Ti = 4A grows as the gain bound falls (no response => slow I). It is a low-confidence result.
  TdLowConf& L=td_.low;L=TdLowConf();
  const auto& a=simple_;
  const float search_gate=10*fmaxf(a.noise,a.local_noise);
  float k=0;
  for(int d=0;d<2;++d){
    const int8_t sign=d==0?1:-1;
    const float u=(float)abs(pulseUs(d==0?Dir::Open:Dir::Close)-(int)s_.neutral_us);
    if(!(u>0))continue;
    double sum=0,wsum=0,noise=0;uint32_t span=0;unsigned n=0,nw=0;uint32_t wspan=0;
    for(unsigned i=0;i<kTdRepAttempts&&i<td_.rep.n;++i){
      const TdRepAttempt& r=td_.rep.att[i];
      if(r.dir!=sign||!r.driven_ms||!isfinite(r.resp))continue;
      if(r.outcome==1){sum+=r.resp;span+=r.driven_ms;noise=fmax(noise,r.noise);++n;}
      else if(r.outcome==2){wsum+=fabsf(r.resp);wspan+=r.driven_ms;noise=fmax(noise,r.noise);++nw;}
    }
    float resp=0,gate=(float)(10*noise);uint32_t ms=0;uint8_t src=0;
    if(n&&gate>0){const float m=(float)(sum/n);ms=span/n;resp=fmaxf(m,gate);src=m>=gate?1:2;}
    else if(nw&&gate>0){ms=wspan/nw;resp=fmaxf((float)(wsum/nw),gate);src=4;}
    else if(search_gate>0){
      for(unsigned i=0;i<al_ladder_.legs&&i<kAlignLadderRungs;++i)
        if(al_ladder_.direction[i]==sign&&al_ladder_.delivered[i]>ms){ms=al_ladder_.delivered[i];resp=fmaxf(fabsf(al_ladder_.delta[i]),search_gate);}
      if(ms){gate=search_gate;src=3;}
    }
    if(!src||!ms||!(resp>0)||!isfinite(resp))continue;
    const float kdir=resp/(ms*.001f*u);
    if(!(kdir>0)||!isfinite(kdir))continue;
    L.gain_src[d]=src;L.span_ms[d]=(uint16_t)(ms<0xffffu?ms:0xffffu);L.resp[d]=resp;L.gate[d]=gate;L.k_dir[d]=kdir;
    k=fmaxf(k,kdir);
  }
  float tau=0,dead=0;
  for(int d=0;d<2;++d){float rh,ta,de;if(td_.rep.prov[d]==1&&hiModel(d,&rh,&ta,&de)){tau=fmaxf(tau,ta);dead=fmaxf(dead,de);L.timing_src=1;}}
  if(L.timing_src!=1){const float obs=tune_.minimum_ms?1.0f:2.0f;tau=dead=.5f*obs;L.timing_src=tune_.minimum_ms?2:3;}
  L.k=k;L.tau=tau;L.dead=dead;
  float ratio=0;for(int d=0;d<2;++d)ratio=fmaxf(ratio,isfinite(td_.rep.evidence[d])?clampf(td_.rep.evidence[d],0,1):1);
  if(!td_.rep.n)ratio=1;   // no repeated attempt at all (clean search exhaustion): evidence unknown, full shrink
  const double cap=tunePlacementController().kp/(1+(double)ratio);
  L.ratio=ratio;L.cap=(float)cap;
  if(!(k>0)||!isfinite(k)||!(tau>0)||!isfinite(tau)||!(dead>=0)||!isfinite(dead)||!(cap>0)){L.result=2;return false;}
  const double rr=isfinite(s_.response_ratio)?fmin(20.0,fmax(1.0,(double)s_.response_ratio)):1.0;   // settings response_ratio
  const double theta=dead+.0005*(double)tune_.period_ms;
  const double a_cap=(1+sqrt(1+cap*k*tau))/(2*cap*k);   // root of cap*k*A^2 - A - tau/4 = 0
  double A=fmax((1+rr)*theta,a_cap);
  L.A_cap=(float)a_cap;L.capped=a_cap>=(1+rr)*theta;
  SpeedConfig c;
  for(unsigned i=0;i<8;++i){
    c=SpeedConfig();c.valid=true;c.law=1;c.model_origin=0;c.delay_origin=0;
    c.kp=(float)((1+tau/(4*A))/(k*A));c.ki=(float)(1/(4*k*A*A));c.kd=(float)(tau/(k*A));
    if(c.kp<=(float)cap)break;
    A=nextafter(A,INFINITY)*(1+1e-7);
  }
  L.A=(float)A;L.ti=c.ki>0?c.kp/c.ki:0;L.td=c.kp>0?c.kd/c.kp:0;
  if(!(c.kp>0&&c.ki>0&&c.kd>0)||c.kp>(float)cap||!validSpeedTuple(c)){L.result=2;return false;}
  L.result=1;*out=c;return true;
}
void Engine::simpleBlocked(uint32_t now,Dir d){
  lr322_|=kLrDirectionBlocked;
  if(ep_.why(d)==kEpEndpoint)finishTune(false,"튜닝 불가: 끝점으로 필요한 압력 범위 도달 불가",now,kTdAlign);
  else finishTune(false,"전류 보호: 필요한 방향 차단",now,kTdTrip);
}
bool Engine::simpleOpenReady(uint32_t now) const{
  // Check both the quiet reference and newest gauge under the write gate.
  // A direction that cannot safely start is neither swapped nor consumed.
  return pressureUsable(now)&&fmaxf(simple_.reference,gauge_mm_)+simple_.local_noise<s_.target_max_mmh2o;
}
bool Engine::simpleMove(uint32_t now,Dir d,uint32_t ms,uint16_t off){
  if(!ms||ms>=kAlignLadderCeilingMs){finishTune(false,"시험 펄스 시간 한도",now,kTdPulseTime);return false;}
  const uint16_t restore=tune_off_us_;tune_off_us_=off;
  const auto result=applyPulse(d,ms,now);tune_off_us_=restore;
  if(result)return true;
  if(result.mask&(kRfStop|kRfEpoch))return false;
  if(result.mask&kRfEndpoint){simpleBlocked(result.at,d);return false;}
  if(result.mask&kRfCurHealth){if(!result.fresh)enterFault(result.fault,result.at);return false;}
  if(result.fresh||(result.mask&kRfRender))return false; // Preparing never consumes a rung or a placement cycle
  if(result.mask&kRfGoal){simpleReview(result.at,kTdHeadroom,"압력 보호: 다음 펄스에 필요한 여유 부족");return false;}
  finishTune(false,"시험 구동 최종 출력 조건 변경",result.at,result.code);return false;
}
void Engine::simpleTick(uint32_t now){
  auto& a=simple_;
  if(a.pressure_bad){finishTune(false,"압력 취득 불연속 또는 무효",now,kTdPressure);return;}
  if(stop_pending_.load()||command_epoch_!=inputEpoch())return;
  const auto dir=[&](){return a.dir>0?Dir::Open:Dir::Close;};
  if(a.stage==SimplePlace){
    if(pulse_tripped_){simpleBlocked(now,last_pulse_dir_>0?Dir::Open:Dir::Close);return;}
    if(tune_leased_){
      if(!takeTunePressureCut()&&fabsf(tune_.target-gauge_mm_)>a.tol-a.place_guard)return;
      endPulse(now,false);ctl_=C_WAIT;
    }
    if(elapsedMs(now,al_t0_)>=kAlignWallMs||a.place_drive>=kGoalDriveCapMs){
      simpleReview(now,kTdHeadroom,"시작 압력 접근 한도: 새 계수 미측정");return;
    }
    const float error=tune_.target-gauge_mm_;
    if(fabsf(error)<=a.tol-a.place_guard){
      // Observe only after the configured neutral frame, never in the OFF part of PWM.
      if(!act_.controlNeutralReady())return;
      simpleStage(SimpleReference,now,TunePhase::Baseline,"중립: 새 압력 기준과 노이즈 측정");return;
    }
    const int8_t sign=error>0?1:-1;const Dir d=sign>0?Dir::Open:Dir::Close;
    if(ep_.blocked(d)){simpleBlocked(now,d);return;}
    if(!act_.controlNeutralReady()||render_hold_.load())return;
    // R19: Tune placement PI (Kp 1, Ki 0.2/s, Kd 0) toward the error, within the same configured output
    // bounds/duty law as Manual/Program. The integral is never applied against the current error.
    const SpeedConfig& c=tunePlacementController();
    const float maximum=pressurePwmMax(s_);
    const float minimum=maximum*s_.min_drive_pct*.01f;
    const float integral=a.place_i*error>0?c.ki*fabsf(a.place_i):0;
    const float request=fminf(maximum,c.kp*fabsf(error)+integral);
    const uint32_t period=s_.spd_period_ms;
    if(!(minimum>0&&period&&isfinite(request))){finishTune(false,"공장 PI 구동 설정 무효",now,kTdBadState);return;}
    if(a.place_dir!=sign){a.place_dir=sign;a.cycle=now;a.debt=0;}
    if((int32_t)(now-a.cycle)<0)return;
    const uint32_t delay=elapsedMs(now,a.cycle);
    const float debt=delay>=period?0:a.debt;
    const float duty=request>=minimum?period:debt+period*request/minimum;
    const uint32_t on=request>=minimum?period:duty<21?0:(uint32_t)fminf(period,floorf(duty));
    if(on){
      const uint16_t offset=(uint16_t)lroundf(fmaxf(request,minimum));
      if(on>kGoalDriveCapMs-a.place_drive){simpleReview(now,kTdHeadroom,"시작 압력 구동 한도");return;}
      if(!simpleMove(now,d,on,offset))return;
      a.place_drive+=on;a.cycle=move_edge_+period;
    }else a.cycle=now+period;
    a.debt=request>=minimum?0:duty-on;
    return;
  }
  if(a.stage==SimpleSearchDrive||a.stage==SimpleFitDrive){
    const bool fit=a.stage==SimpleFitDrive;
    if(pulse_tripped_){simpleBlocked(now,dir());return;}
    if(takeTunePressureCut()){
      endPulse(now,false);ctl_=C_WAIT;
      identify_.cancel();lr322_|=kLrTargetReached;
      finishTune(false,"방향 압력 보호: 펄스 중단, 다른 폭으로 재구동 안 함",now,kTdPressureLimit);return;
    }
    if(tune_leased_)return; // native expiry consumes exactly the original rectangle
    const uint32_t delivered=elapsedMs(last_pulse_end_,pulse_start_);
    if(delivered!=a.duration||!a.drive_seen||a.current_gap||elapsedMs(a.last_drive,a.first_drive)<20||
       elapsedMs(last_pulse_end_,a.last_drive)>=kFeFreshMs){
      finishTune(false,"시험 구동 시간 또는 유효 출력/전류 표본 불완전",now,kTdPulseTime);return;
    }
    ctl_=C_WAIT;
    const int k=a.dir>0?0:1;
    if(fit){
      td_.pulse[k].delivered_ms=(uint16_t)delivered;
      simpleStage(SimpleFitObserve,last_pulse_end_,a.dir>0?TunePhase::OpenObserve:TunePhase::CloseObserve,"최소 펄스: 압력 응답 측정 및 PID 계산");
    }else{
      al_ladder_.delivered[al_ladder_.legs-1]=delivered;
      simpleStage(SimpleSearchObserve,last_pulse_end_,TunePhase::SeekSettle,"펄스 전후 압력 비교");
    }
    return;
  }
  if(a.stage==SimpleFitObserve){
    // Fixed post-neutral observation per attempt; the attempt is judged, never fitted alone.
    if(elapsedMs(now,a.since)<kRepObserveMs||!act_.controlNeutralReady())return;
    repFinish(now);return;
  }
  if(a.stage==SimpleAverage){
    if(!act_.controlNeutralReady())return;
    while(a.fit_k<2){
      const int k=a.fit_k;
      if(!a.rep_built){
        if(!repTrace(k,now)){++a.fit_k;continue;}   // nothing usable to fit: provenance decided in review
        a.rep_built=true;
        tune_.phase=k==0?TunePhase::OpenObserve:TunePhase::CloseObserve;tune_phase_start_=now;tdEnter(now);
      }
      ProbeModel model;const bool ok=identify_.step(&model);
      if(!ok&&identify_.pending())return;   // bounded identifier work per tick
      LagFitDiag diag;identify_.diagnostic(&diag);tdProbe(k,3,now);
      td_.rep.fit_stage[k]=diag.stage;
      if(ok&&diag.end>0&&model.valid){
        (k==0?first_model_:hi_close_model_)=model;
        // The offset that direction's attempts actually used, not an unachievable request.
        tune_hi_us_=(uint16_t)abs(pulseUs(k==0?Dir::Open:Dir::Close)-(int)s_.neutral_us);
        td_.spd.u_hi=tune_hi_us_;
        hi_ms_[k]=td_.rep.driven_ms[k];td_.rep.prov[k]=1;tune_.fitted_dirs|=(uint8_t)(1u<<k);
      }
      a.rep_built=false;++a.fit_k;return;
    }
    if(render_hold_.load())return;
    const bool any=td_.rep.prov[0]==1||td_.rep.prov[1]==1;
    simpleReview(outputNow(),any?kTdLimited:kTdNoResponse,"실측 변동폭 또는 적합도 부족: 새 계수 식별 안 됨");return;
  }
  const bool observe=a.stage==SimpleSearchObserve;
  // Neutral reference / admission renewals (Preparing, render hold, placement recheck) share the existing
  // positioning wall that also bounds factory-P placement; it restarts only at a return to placement.
  if(a.stage==SimpleReference&&elapsedMs(now,al_t0_)>=kAlignWallMs){
    finishTune(false,"시작 압력 접근 한도: 새 계수 미측정",now,kTdHeadroom);return;
  }
  if(!act_.controlNeutralReady()||elapsedMs(now,a.since)<(observe?2000u:1000u))return;
  const auto& w=a.win;
  if(w[0].n<5||w[1].n<5||elapsedMs(w[0].last,w[0].first)<250||elapsedMs(w[1].last,w[1].first)<250){
    finishTune(false,"압력 기준 표본 불완전",now,kTdPressure);return;
  }
  const float m0=w[0].mean(),m1=w[1].mean(),mean=.5f*(m0+m1);
  const float span=fmaxf(w[0].hi,w[1].hi)-fminf(w[0].lo,w[1].lo);
  const float noise=fmaxf(1.0f/(256.0f*kPaPerMmH2O),span*.5f);
  if(a.stage==SimpleInitial){
    a.tol=fmaxf(fmaxf(kAlignTolMm,2*noise),s_.deadband_mmh2o+noise);
    a.place_guard=noise;td_.al.tol=a.tol;al_t0_=now;
    simpleStage(SimplePlace,now,TunePhase::Align,"공장 PI 제어: 시작 압력 이동");return;
  }
  if(observe){
    const float response=(mean-a.reference)*a.dir;
    const unsigned i=al_ladder_.legs-1;
    al_ladder_.delta[i]=response;
    // The last two half-window means must agree to the measured noise scale.
    // Pre-pulse half-window drift widens the detection bound, not the measured response.
    const float gate=10*fmaxf(a.noise,a.local_noise);
    if(response>=gate&&fabsf(m1-m0)<=fmaxf(a.noise,a.local_noise)){
      tune_.minimum_ms=(uint16_t)a.duration;tune_.minimum_dir=a.dir;tune_.minimum_symmetric=true;
      td_.minimum_ms=tune_.minimum_ms;td_.minimum_dir=a.dir;td_.minimum_symmetric=true;
      al_ladder_.end=kAlEndResponse;
      // R18: the one common duration for every repeated attempt; the search rectangle itself is excluded.
      td_.rep.duration_ms=(uint16_t)a.duration;td_.rep.search_dir=a.dir;a.rep_n=0;
      memset(rep_sum_,0,sizeof rep_sum_);memset(rep_cnt_,0,sizeof rep_cnt_);
      rep_noise_[0]=rep_noise_[1]=0;rep_driven_[0]=rep_driven_[1]=0;
      td_.rep.fit_stage[0]=td_.rep.fit_stage[1]=0xff;   // not evaluated
      al_t0_=now;a.cycle=now;a.place_dir=0;a.debt=0;a.returning=true;
      simpleStage(SimplePlace,now,TunePhase::Align,"공장 PI 제어: 시작 압력 복귀");return;
    }
    uint32_t next;
    const AlignLadderStep step=alignLadderNext(a.duration,&next);
    if(step!=kLadderNext){
      al_ladder_.end=kAlEndPolicyCeiling;al_ladder_.refused_next=2*a.duration;
      // Clean exhaustion (every rung delivered and judged, next one at/above the policy ceiling) is a
      // normally completed insufficient response: unsaved low-confidence PID (R21), no minimum, no observed direction,
      // and no further pulse. Search rows never enter a fit.
      a.exhausted=step==kLadderCeiling;
      simpleReview(now,kTdNoResponse,"3초 한도 전 최소 펄스 미확인: 새 계수 미측정");return;
    }
    a.duration=next;a.dir=-a.dir;
    simpleStage(SimpleReference,now,TunePhase::Baseline,"중립: 반대 방향 펄스 기준 측정");return;
  }
  // Recheck placement using the quiet mean, not just the threshold sample.
  if((!a.dir||a.returning)&&fabsf(tune_.target-mean)>a.tol){
    a.place_guard=fmaxf(a.place_guard,fminf(noise,.5f*a.tol));
    simpleStage(SimplePlace,now,TunePhase::Align,"공장 PI 제어: 시작 압력 이동");return;
  }
  if(elapsedMs(now,a.since)>1300){
    simpleStage(SimpleReference,now,TunePhase::Baseline,"중립: 새 압력 기준과 노이즈 측정");return;
  }
  // Fresh local reference for every rung; no reuse of a previous pressure level.
  if(!a.dir){
    a.dir=tuneOpenReady(now)&&mean+noise<tune_.target?1:-1;a.noise=noise;
    td_.base_ok=true;td_.base_mean=mean;td_.base_noise=noise;
    td_.base_n=(uint16_t)(w[0].n+w[1].n);td_.base_eval_t=now;
    td_.base_min=fminf(w[0].lo,w[1].lo);td_.base_max=fmaxf(w[0].hi,w[1].hi);
  }
  a.reference=mean;a.local_noise=fmaxf(noise,fabsf(m1-m0));
  const bool fit=a.returning;
  const Dir d=dir();
  if(ep_.blocked(d)){simpleBlocked(now,d);return;}
  if(d==Dir::Open?!simpleOpenReady(now):fminf(mean,gauge_mm_)<=0){
    simpleReview(now,kTdHeadroom,"압력 보호: 필요한 방향의 구동 여유 부족");return;
  }
  if(!fit&&(!alignLadderCarrier()||a.duration>=kAlignLadderCeilingMs)){
    finishTune(false,"캐리어 또는 시험 펄스 시간 조건 불충족",now,kTdPulseTime);return;
  }
  if(render_hold_.load())return;
  const int k=a.dir>0?0:1;
  // Placement and search are deliberately emitted as exploration, not fit traces.
  td_in_seek_=!fit;
  if(fit){tune_pulse_ms_=tune_close_ms_=a.duration;tdReq(k,now);}
  if(!simpleMove(now,d,a.duration,tune_hi_us_))return;
  a.drive_seen=false;a.current_gap=false;a.first_drive=a.last_drive=0;
  if(fit){
    tune_.baseline=mean;open_baseline_=mean;
    TdRepAttempt& r=td_.rep.att[a.rep_n<kTdRepAttempts?a.rep_n:kTdRepAttempts-1];
    r=TdRepAttempt();r.dir=a.dir;r.nominal_ms=(uint16_t)a.duration;r.t_ref=now;r.ref=mean;r.noise=fmaxf(a.noise,a.local_noise);
    if(td_.rep.attempted[k]<255)++td_.rep.attempted[k];
    td_.rep.n=(uint8_t)(a.rep_n+1);td_.rev++;
    simpleStage(SimpleFitDrive,move_edge_,a.dir>0?TunePhase::OpenPulse:TunePhase::ClosePulse,"최소 펄스 독립 측정: STOP 가능");
  }else{
    const unsigned i=al_ladder_.legs++;
    al_ladder_.nominal[i]=a.duration;al_ladder_.direction[i]=a.dir;
    simpleStage(SimpleSearchDrive,move_edge_,TunePhase::SeekBurst,"응답 탐색 펄스: STOP 가능");
  }
}
