#include "pc_ui.h"
#include "ui_ids.h"
#include "ui_util.h"
#include "pc_rate.h"   // R22B: RateFail codes of the typed refusal detail
#include "ui_numfmt.h"   // Main118: cmH2O text boundary
#include <math.h>
#include <initializer_list>
namespace pc {
using namespace ui;
void Ui::buildAutotune(){
 tune_target_=safeClamp(tune_target_,0,be_.settings().target_max_mmh2o);
 addHeader(S_AT_TITLE_SPD,true);   // R21A: the run's controller mode is visible
 int i=addW(0,K_ROW,AT_TARGET,8,36,304,36,ST_FLAT_ROW,0);setStr(0,i,S_MAN_TARGET);setDyn2(0,i,"",FONT_20B,32);
 i=addW(0,K_LABEL,61,238,44,60,18,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_LABEL,60,12,36,296,30,ST_LABEL,F_LEFT|F_HIDDEN);setStr(0,i,S_AT_PHASE_TITLE);
 i=addW(0,K_LABEL,AT_PRESSURE,8,72,108,14,ST_HOME_OK,F_LEFT);setStr(0,i,S_PLOT_MEASURED);
 i=addW(0,K_LABEL,AT_PRESSURE+41,124,72,76,14,ST_HOME_TARGET,F_LEFT);setStr(0,i,S_PLOT_REQUEST);
 i=addW(0,K_LABEL,AT_PRESSURE+40,204,72,108,14,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_12,40);
 i=addW(0,K_GRAPH,AT_GRAPH,8,88,304,56,ST_GRAPH,0);graphInit(0,i,G_LIVE);
 i=addW(0,K_LABEL,AT_PHASE,8,148,304,40,ST_LABEL2,F_LEFT|F_WRAP);setDyn(0,i,"",FONT_14,112);
 i=addW(0,K_LABEL,62,8,172,304,20,ST_LABEL2,F_LEFT|F_HIDDEN);setStr(0,i,S_AT_SUBLINE);
 i=addW(0,K_LABEL,100,12,42,296,30,ST_HOME_OK,F_LEFT|F_HIDDEN);setDyn(0,i,"",FONT_20B,64);
 i=addW(0,K_LABEL,101,12,82,296,40,ST_LABEL2,F_LEFT|F_WRAP|F_HIDDEN);setDyn(0,i,"",FONT_14,128);
 i=addW(0,K_LABEL,102,12,128,296,44,ST_LABEL2,F_LEFT|F_WRAP|F_HIDDEN);setDyn(0,i,"",FONT_14,128);
 i=addW(0,K_BUTTON,AT_START,8,kFooterY,112,kBtnH,ST_PRIMARY,F_HOLD);setStr(0,i,S_AT_HOLD);
 i=addW(0,K_BUTTON,AT_APPLY,128,kFooterY,64,kBtnH,ST_BTN,0);setStr(0,i,S_AT_APPLY);
}
void Ui::updateAutotune(const Snapshot& snap){
 graphLiveUpdate(now_);const TuneStatus t=be_.tune();const bool active=tunePhaseRunning(t.phase);
 // 결과 화면: Review 후보(저장 대기 포함) 또는 이미 확정된 저장 결과. 기존 위젯(100..102, AT_START, AT_APPLY)만 재사용합니다.
 // R21: decided once, before any visibility write, so every widget gets exactly one final hidden state per update. Writing
 // a transient state and then its opposite (R20: AT_TARGET/61 shown then hidden, AT_APPLY hidden then shown) made setFlag
 // invalidate and force a full redraw on every tick, blinking the result title and the Details dialog above it.
 const bool result=(t.phase==TunePhase::Review&&t.spd_candidate.valid)||((t.phase==TunePhase::Review||t.phase==TunePhase::Cancelled)&&t.persistence>=2&&t.persistence<=5);
 char b[88],v[16];fmtCmShortest(v,sizeof(v),g_.ymax4/4.0f);ufmt(b,sizeof(b),kStrText[S_PLOT_RANGE_TIME],v);setDyn(0,findWidget(0,AT_PRESSURE+40),b,FONT_12,40);fmtCm(v,sizeof(v),active?t.target:tune_target_,0);
 setDyn2(0,findWidget(0,AT_TARGET),v,FONT_20B,32);
 setFlag(0,findWidget(0,61),F_HIDDEN,active||result);
 setFlag(0,findWidget(0,AT_TARGET),F_HIDDEN,active||result);setFlag(0,findWidget(0,60),F_HIDDEN,!active||result);
 const Settings& st=be_.settings();
 const bool nonquiet=snap.servo_attached&&(snap.move_dir!=0||snap.servo_us!=st.neutral_us);
 const bool cand=t.spd_candidate.valid;
 const bool fresh_cand=cand&&t.generation==st.generation&&t.period_ms==st.spd_period_ms&&t.max_us==pressurePwmMax(st)&&
   t.coeff_src!=kMsNone&&t.coeff_src!=kMsInitial&&t.coeff_src!=kMsRetained&&(!(t.quality&kTqNoModel)||t.low_confidence);
 if(t.phase==TunePhase::Review&&cand&&t.limited)setDyn(0,findWidget(0,AT_PHASE),t.message,FONT_12,112);   // review M2: a LIMITED Review says so
 else if(t.phase==TunePhase::Review&&cand){char kp[16],ki[16],kd[16],r[112];fmtFixed(kp,sizeof(kp),t.spd_candidate.kp,3);fmtFixed(ki,sizeof(ki),t.spd_candidate.ki,3);fmtFixed(kd,sizeof(kd),t.spd_candidate.kd,3);ufmt(r,sizeof(r),kStrText[S_AT_REVIEW_SPD],kp,ki,kd,(int)t.spd_candidate.open_us,(int)t.spd_candidate.close_us);setDyn(0,findWidget(0,AT_PHASE),r,FONT_12,112);}
 else if(active){static const int phaseText[5]={S_AT_BASELINE_B,S_AT_OPEN_PULSE_B,S_AT_OPEN_OBSERVE_B,S_AT_CLOSE_PULSE_B,S_AT_CLOSE_OBSERVE_B};
  // R22: the speed-mode rate stage (12..15 are never entered by R22).
  const bool rate=t.phase>=TunePhase::OpenPulseLo;
  const int phaseStr=t.phase==TunePhase::SeekSettle?S_AT_SEEK_SETTLE_B:(t.phase==TunePhase::SeekBurst?S_AT_SEEK_BURST_B:(t.phase==TunePhase::Rebaseline?S_AT_REBASE_B:
   rate?(t.phase==TunePhase::RatePulse?S_AT_RATE_PULSE_B:S_AT_RATE_SETTLE_B):phaseText[(int)t.phase-1]));
  bool driving=snap.servo_attached&&snap.move_dir!=0&&snap.servo_us!=be_.settings().neutral_us;
  if(t.phase==TunePhase::Align)setDyn(0,findWidget(0,AT_PHASE),t.message,FONT_14,112);   // Main128: target alignment (static Engine literal)
  else if(!driving&&(snap.trip_open_blocked||snap.trip_close_blocked))
    setDyn(0,findWidget(0,AT_PHASE),snap.trip_open_blocked?"열림 전류 보호 · 해당 방향 차단":"닫힘 전류 보호 · 해당 방향 차단",FONT_14,112);
  else setStr(0,findWidget(0,AT_PHASE),driving?S_AT_DRIVING_B:phaseStr);}
 else if(t.phase==TunePhase::Ready)setStr(0,findWidget(0,AT_PHASE),S_AT_WARNING);
 else if(t.detail.why!=0){
  // R22B: the measured refusal detail is formatted HERE (GUI task) from this copy; the Engine keeps only a static message.
  char d2[112],v1[16],v2[16];const char* dn=kStrText[t.detail.dir?S_AT_DIR_CLOSE:S_AT_DIR_OPEN];
  if(t.detail.why==kRfRoom&&t.detail.stat==kDsPlateau){fmtCm(v1,sizeof(v1),t.detail.a,1);fmtCm(v2,sizeof(v2),t.detail.b,1);ufmt(d2,sizeof(d2),kStrText[S_AT_FAIL_PLAT],t.message,v1,v2);}   // R22E
  else if(t.detail.why==kRfRoom){fmtCm(v1,sizeof(v1),t.detail.a,1);fmtCm(v2,sizeof(v2),t.detail.b,1);ufmt(d2,sizeof(d2),kStrText[S_AT_FAIL_ROOM],t.message,v1,v2);}
  else if(t.detail.why==kRfTooFew||t.detail.why==kRfSlope||t.detail.why==kRfInconsistent)ufmt(d2,sizeof(d2),kStrText[S_AT_FAIL_SPAN],t.message,dn,(int)t.detail.u,(int)t.detail.u2);
  else if(t.detail.why==kRfBudget||t.detail.why==kRfRange)ufmt(d2,sizeof(d2),"%s",t.message);
  else{
   // R22C (F5): the detail is the statistic that decided, in its own unit (rate / drift change mm/s, settled response mm,
   // curvature mm/s/s); ratio, pooled z and lack of fit are shown against their decision quantile
   fmtFixed(v1,sizeof(v1),t.detail.a,2);fmtFixed(v2,sizeof(v2),t.detail.b,2);const uint8_t s=t.detail.stat;
   if(s==kDsRatio||s==kDsZ||s==kDsLof||s==kDsPrec)ufmt(d2,sizeof(d2),kStrText[S_AT_FAIL_STAT],t.message,dn,v1,v2);
   else{fmtCm(v1,sizeof(v1),t.detail.a,2);fmtCm(v2,sizeof(v2),t.detail.b,2);}   // Main118: pressure statistics in cmH2O units (same digits, point moved)
   if(!(s==kDsRatio||s==kDsZ||s==kDsLof||s==kDsPrec))ufmt(d2,sizeof(d2),kStrText[s==kDsResp?S_AT_FAIL_RESP:(s==kDsCurv?S_AT_FAIL_CURV:S_AT_FAIL_RATE)],t.message,dn,(int)t.detail.u,v1,v2);}
  setDyn(0,findWidget(0,AT_PHASE),d2,FONT_12,112);}
 else setDyn(0,findWidget(0,AT_PHASE),t.message,FONT_14,112);
 W(0,findWidget(0,AT_PHASE)).r.h=active?24:40;setFlag(0,findWidget(0,62),F_HIDDEN,!active||result);
 int start=findWidget(0,AT_START);setStr(0,start,active?S_AT_RUNNING:S_AT_HOLD);W(0,start).r.w=t.phase==TunePhase::Review?112:kStopX-16;
 setFlag(0,start,F_HOLD,true);
 setFlag(0,start,F_DISABLED,active||running()||snap.state==RunState::Fault);
 setFlag(0,findWidget(0,AT_APPLY),F_HIDDEN,t.phase!=TunePhase::Review&&!result);
 setFlag(0,findWidget(0,AT_TARGET),F_DISABLED,active);
 setFlag(0,findWidget(0,AT_APPLY),F_DISABLED,t.phase!=TunePhase::Review||!fresh_cand||nonquiet);
 for(int id:std::initializer_list<int>{AT_PRESSURE,AT_PRESSURE+40,AT_PRESSURE+41,AT_GRAPH,AT_PHASE})setFlag(0,findWidget(0,id),F_HIDDEN,result);
 for(int id:{100,101,102})setFlag(0,findWidget(0,id),F_HIDDEN,!result);
 if(result){
   const bool stopped=t.phase==TunePhase::Cancelled;
   const char* outcome=t.persistence==0?"오토튠 결과":t.persistence==4?"저장 상태 불명":t.persistence==5?"오류 · 새값 확인":t.persistence==3?"저장 오류 · 이전값":stopped?"정지 중 저장됨":t.limited?"제한값 저장됨":"측정값 저장됨";
   setDyn(0,findWidget(0,100),outcome,FONT_20B,64);
   const char* origin=t.low_confidence?(t.minimum_ms==0?"Low confidence PID / bound only":t.fitted_dirs?"Low confidence PID / weak fit":"Low confidence PID / weak response"):t.fitted_dirs==3?"Limited PID / both fitted":t.fitted_dirs==1?"Limited PID / Open fitted":t.fitted_dirs==2?"Limited PID / Close fitted":t.coeff_src==kMsInitial?"출처: 초기 P 전용 / 모델 미측정":t.spd_candidate.model_origin==2?(t.coeff_src==kMsPartial?"출처: 부분 관측 / 제한":"출처: 기존 부분값 / 제한"):t.coeff_src==kMsRetained&&(t.spd_candidate.model_origin==1||t.spd_candidate.model_origin==3)?"출처: 기존 모델 / 제한":t.coeff_src==kMsUser?"출처: 사용자 계수":t.coeff_src==kMsIdentified&&t.spd_candidate.model_origin==1?"출처: 새 실측":"출처: 기존 계수 / 모델 미측정";
   const bool unaccepted=t.persistence==0||t.persistence==3||t.persistence==4;
   if(t.minimum_ms)ufmt(b,sizeof b,"%s\n%u ms found %s (%s same ms)",origin,(unsigned)t.minimum_ms,t.minimum_dir>0?"Open":"Close",t.minimum_dir>0?"Close":"Open");
   else ufmt(b,sizeof b,"%s%s",unaccepted?"후보 ":"",origin);
   setDyn(0,findWidget(0,101),b,FONT_14,128);
   // R21: a nonzero gain below 0.01 keeps 3 significant digits instead of rounding to 0.000/0.00x (other values unchanged).
   auto gainText=[&](char* o,int cap,float v){int dec=3;if(v>0&&v<.01f){dec=2-(int)floorf(log10f(v));if(dec>9)dec=9;}if(dec>3)fmtDecimals(o,cap,v,dec);else fmtFixed(o,cap,v,dec);};   // Ui::fmtFixed pads only 3 decimals
   char kp[16],ki[16],kd[16],summary[128];gainText(kp,sizeof kp,t.spd_candidate.kp);gainText(ki,sizeof ki,t.spd_candidate.ki);gainText(kd,sizeof kd,t.spd_candidate.kd);
   const char* receipt=t.persistence==0?"후보 계수 · 자동 재시작 없음":t.persistence==4?"후보 계수 · 재시작 없음":t.persistence==5?"새값 읽기확인 · 오류 동반":t.persistence==3?"후보 계수 · 이전값 확인":stopped?"읽기검증 · 자동 재시작 없음":"저장됨 · 읽기검증 · CRC 확인";
   ufmt(summary,sizeof summary,"Kp %s  Ki %s  Kd %s\n%s",kp,ki,kd,receipt);
   setDyn(0,findWidget(0,102),summary,FONT_14,128);
   int detail=findWidget(0,AT_START),ack=findWidget(0,AT_APPLY);W(0,detail).r.w=112;setPtr(0,detail,"상세",FONT_16B);setFlag(0,detail,F_HOLD,false);setFlag(0,detail,F_DISABLED,false);
   if(t.phase==TunePhase::Review&&t.persistence==0){setStr(0,ack,S_SAVE);setFlag(0,ack,F_HIDDEN,false);setFlag(0,ack,F_DISABLED,!fresh_cand||nonquiet);}
   else{setPtr(0,ack,t.persistence==3&&!stopped?"재시도":"확인",FONT_16B);setFlag(0,ack,F_HIDDEN,false);setFlag(0,ack,F_DISABLED,t.persistence==3&&(!fresh_cand||nonquiet));}
 }
 int16_t reference=graphQuarter(active?t.target:tune_target_);bool changed=false;
 for(int column=0;column<g_.w;++column)if(g_.tq[column]!=reference){g_.tq[column]=reference;changed=true;}
 if(changed)graphMark(0,g_.w-1);
}
void Ui::actAutotune(int id){
 switch(id){
  case ID_BACK:be_.stop(StopReason::Back);goBack();break;
  case AT_TARGET:openEdit(0);break;
  case AT_MINUS:tune_target_=safeClamp(tune_target_-25,0,be_.settings().target_max_mmh2o);break;
  case AT_PLUS:tune_target_=safeClamp(tune_target_+25,0,be_.settings().target_max_mmh2o);break;
  case AT_START:{const TuneStatus t=be_.tune();if((t.phase==TunePhase::Review&&t.spd_candidate.valid)||(t.phase==TunePhase::Cancelled&&t.persistence>=2&&t.persistence<=5)){openConfirm(CA_NONE,S_AT_TITLE,t.message,-1,S_OK,S_CANCEL);}else startResultToast(be_.startAutotuneAt(tune_target_,touch_epoch_));break;}
  case AT_APPLY:{const TuneStatus t=be_.tune();if(t.persistence>=2&&(t.persistence!=3||t.phase!=TunePhase::Review)){goBack();break;}const bool lim=t.limited;applyResultToast(be_.applyAutotuneAt(touch_epoch_),lim);break;}   // 명시 저장 또는 저장 완료 확인; 자동 운전 재시작 없음.
  default:break;
 }
}
}
