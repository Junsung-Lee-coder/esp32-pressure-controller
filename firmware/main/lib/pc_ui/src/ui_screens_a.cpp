// ui_screens_a.cpp -- Home, Menu, Manual, Record
#include "pc_ui.h"
#include "ui_util.h"
#include "ui_ids.h"
#include "ui_numfmt.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

namespace pc {
using namespace ui;

// ---------------------------------------------------------------- shared bits
static void pressText(char* out, int cap, const Snapshot& s) {
  if (!s.pressure_valid || !(s.pressure_mmh2o == s.pressure_mmh2o)) { ufmt(out, (size_t)cap, "--"); return; }
  const float p = safeClamp(s.pressure_mmh2o, -9999.0f, 99999.0f);
  long v = (long)(p >= 0 ? p + 0.5f : p - 0.5f);
  if (v > 99999) v = 99999;
  if (v < -9999) v = -9999;
  ufmt(out, (size_t)cap, "%ld", v);
  textMmToCm(out);   // Main118: the same whole-mmH2O rounding, shown as cmH2O with one decimal (1234 -> "123.4", -9999 -> "-999.9")
}

static int stateStr(RunState st) {
  switch (st) {
    case RunState::Run: return S_ST_RUN;
    case RunState::Jog: return S_ST_JOG;
    case RunState::Fault: return S_ST_FAULT;
    case RunState::Cal: return S_ST_CAL;
    default: return S_ST_STOPPED;
  }
}

// ---------------------------------------------------------------- HOME
void Ui::buildHome(){
 addHeader(S_HOME_TITLE,false);
 int i=addW(0,K_LABEL,HM_STATE,204,4,108,24,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_14,64);
 i=addW(0,K_DOT,100,264,13,6,6,ST_LABEL2,0);
 i=addW(0,K_NUMERAL,HM_NUM,20,48,192,56,ST_NUM,F_LEFT);W(0,i).val=0;setDyn(0,i,"",FONT_D40,10);
 i=addW(0,K_LABEL,HM_UNIT,216,76,88,20,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_GRAPH,HM_GRAPH,16,120,288,48,ST_GRAPH,0);graphInit(0,i,G_LIVE);
 i=addW(0,K_LABEL,HM_AX60,222,168,82,14,ST_LABEL2,F_RIGHT);setStr(0,i,S_AXIS_60S);
 static const int ids[3]={HM_MANUAL,HM_PROGS,HM_MENU};static const int texts[3]={S_NAV_MANUAL,S_NAV_PROGRAMS,S_SET_TITLE};
 for(int k=0;k<3;++k){
#if PC_CORE_MINIMAL
  const uint16_t flags = (ids[k] == HM_PROGS) ? (F_HIDDEN | F_DISABLED) : 0;
#else
  const uint16_t flags = 0;
#endif
  i=addW(0,K_BUTTON,(uint8_t)ids[k],8+k*104,kFooterY,96,kBtnH,ST_HOME_NAV,flags);setStr(0,i,texts[k]);
 }
}
static bool homeProgramView(const Snapshot& s) {
#if PC_CORE_MINIMAL
 (void)s; return false;
#else
 return s.program_loaded && s.source==RunSource::Program &&
   (s.state==RunState::Run || s.phase==ProgPhase::Delay || s.phase==ProgPhase::Running || s.prog_life==kPlEndHold);
#endif
}
void Ui::updateHome(const Snapshot& snap){
#if PC_CORE_MINIMAL
 setFlag(0,findWidget(0,HM_PROGS),F_HIDDEN,true);
 setFlag(0,findWidget(0,HM_PROGS),F_DISABLED,true);
#else
 const bool monitor=homeProgramView(snap);
 setStr(0,findWidget(0,HM_PROGS),monitor?S_NAV_RUNVIEW:S_NAV_PROGRAMS);
 // A foreign work screen would cancel Manual RUN on the next Ui tick.
 // Keep that navigation visibly locked; Settings remains a passive view.
 setLock(0,findWidget(0,HM_PROGS),running()&&!monitor);
#endif
 char b[48];int i=findWidget(0,HM_STATE);
 W(0,i).kind=snap.state==RunState::Fault?K_BUTTON:K_LABEL;
  Rect status=rcMake(204,snap.state==RunState::Fault?0:4,108,snap.state==RunState::Fault?32:24);
  if(W(0,i).r.y!=status.y||W(0,i).r.h!=status.h){invalidate(W(0,i).r);W(0,i).r=status;}
 const bool pressure_bad=!snap.pressure_valid || snap.pressure_age_ms>300;
 const bool current_bad=!snap.cur_valid || snap.cur_age_ms>100;
 const char* text=snap.state==RunState::Fault?kStrText[S_FAULT_REOPEN]:pressure_bad?kStrText[S_SENSOR_NONE]:current_bad?kStrText[S_CUR_INVALID]:kStrText[stateStr(snap.state)];
 setDyn(0,i,text,FONT_14,64);W(0,i).style=snap.state==RunState::Fault||pressure_bad||current_bad?ST_WARN:ST_LABEL2;
 pressText(b,sizeof(b),snap);setDyn(0,findWidget(0,HM_NUM),b,FONT_D40,10);{int unit=findWidget(0,HM_UNIT),x=28+numeralWidth(b);if(W(0,unit).r.x!=x){TextMetrics oldInk;if(measure(0,unit,0,&oldInk)&&oldInk.any){
   int damage=x-W(0,unit).r.x;if(damage<0)damage=-damage;
   if(damage>oldInk.ink_x1-oldInk.ink_x0)damage=oldInk.ink_x1-oldInk.ink_x0;
   const int dx=x>W(0,unit).r.x?oldInk.ink_x0:oldInk.ink_x1-damage;
   invalidate(rcMake(dx,oldInk.ink_y0,damage,oldInk.ink_y1-oldInk.ink_y0));
  }else invalidate(W(0,unit).r);W(0,unit).r.x=(int16_t)x;}}
  {int dot=findWidget(0,100),x=(snap.state==RunState::Fault?292:300)-fontWidth(FONT_14,text);if(W(0,dot).r.x!=x){invalidate(W(0,dot).r);W(0,dot).r.x=(int16_t)x;}W(0,dot).style=W(0,findWidget(0,HM_STATE)).style;}graphLiveUpdate(now_);
}
void Ui::actHome(int id){
 if(id==HM_STATE&&be_.snapshot().state==RunState::Fault){openFault();return;}
 if(id==HM_MANUAL)gotoScreen(SC_MANUAL,true);
#if !PC_CORE_MINIMAL
 else if(id==HM_PROGS)gotoScreen(homeProgramView(be_.snapshot())?SC_PROGRUN:SC_PROGLIST,true);
#endif
 else if(id==HM_MENU)gotoScreen(SC_SETTINGS,true);
}

// ---------------------------------------------------------------- MENU
void Ui::buildMenu() {
  addHeader(S_MENU_TITLE, true);
  static const struct { int id, str; } t[6] = {
      {MN_MANUAL, S_MENU_MANUAL}, {MN_LIST, S_MENU_LIST}, {MN_CREATE, S_MENU_CREATE},
      {MN_RECORD, S_MENU_RECORD}, {MN_SETTINGS, S_MENU_SETTINGS}, {MN_HELP, S_MENU_HELP}};
  for (int k = 0; k < 6; k++) {
    const int col = k % 3, row = k / 3;
#if PC_CORE_MINIMAL
    const bool excl = (t[k].id == MN_LIST || t[k].id == MN_CREATE || t[k].id == MN_RECORD);
    const uint16_t flags = F_WRAP | (excl ? (F_HIDDEN | F_DISABLED) : 0);
#else
    const uint16_t flags = F_WRAP;
#endif
    const int i = addW(0, K_BUTTON, (uint8_t)t[k].id, 8 + col * 104, 40 + row * 68, 96, 60, ST_BTN, flags);
    setStr(0, i, t[k].str);
  }
  const int l = addW(0, K_LABEL, MN_LOCK, 8, 184, 216, 48, ST_WARN, F_LEFT | F_WRAP | F_HIDDEN);
  setStr(0, l, S_LOCK_RUN);
}

void Ui::updateMenu(const Snapshot&) {
  const bool run = running();
#if !PC_CORE_MINIMAL
  setLock(0, findWidget(0, MN_LIST), run);
  setLock(0, findWidget(0, MN_CREATE), run);
  setLock(0, findWidget(0, MN_RECORD), run);
#endif
  setFlag(0, findWidget(0, MN_LOCK), F_HIDDEN, !run);
}

void Ui::actMenu(int id) {
  switch (id) {
    case ID_BACK: goBack(); break;
    case MN_MANUAL: gotoScreen(SC_MANUAL, true); break;
#if !PC_CORE_MINIMAL
    case MN_LIST: gotoScreen(SC_PROGLIST, true); break;
    case MN_CREATE: gotoScreen(SC_CREATE, true); break;
    case MN_RECORD: gotoScreen(SC_RECORD, true); break;
#endif
    case MN_SETTINGS: gotoScreen(SC_SETTINGS, true); break;
    case MN_HELP: gotoScreen(SC_HELP, true); break;
    default: break;
  }
}

// ---------------------------------------------------------------- MANUAL
// Main113 reflow (one 320x240 screen, nothing clipped or overlapped): numeral/graph 32..70, status line 70..86, target row 86..118,
// slider + time limit 120..152, the four direct valve controls 154..192 above the unchanged footer (hold Start + STOP at 196).
// The slider's 0/max captions gave way to the control row; the target value stays in the field, the ceiling in its keypad range.
void Ui::buildManual(){
 addHeader(S_MAN_TITLE,true,116);
 int i=addW(0,K_LABEL,MA_STATE,196,4,116,24,ST_LABEL2,F_RIGHT);setStr(0,i,S_ST_STOPPED);W(0,i).font=FONT_12;
 i=addW(0,K_DOT,100,270,13,6,6,ST_LABEL2,0);
 i=addW(0,K_NUMERAL,MA_NUM,12,32,136,38,ST_NUM,F_LEFT);W(0,i).val=0;setDyn(0,i,"",FONT_D40,10);
 i=addW(0,K_LABEL,MA_UNIT,136,52,58,18,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_GRAPH,MA_GRAPH,200,36,108,32,ST_GRAPH,0);graphInit(0,i,G_LIVE);
 i=addW(0,K_LABEL,MA_CUR,12,70,296,16,ST_WARN,F_LEFT);setDyn(0,i,"",FONT_12,96);
 const int ids[4]={MA_COARSE_MINUS,MA_MINUS,MA_PLUS,MA_COARSE_PLUS};
 const char* const signs[4]={"--","-","+","++"};const int xs[4]={8,46,240,278};
 for(int k=0;k<4;++k){i=addW(0,K_BUTTON,(uint8_t)ids[k],xs[k],86,34,32,ST_CIRCLE,0);setPtr(0,i,signs[k],FONT_16B);}
 i=addW(0,K_FIELD,MA_TARGET,84,86,152,32,ST_OPEN_FIELD,0);setStr(0,i,S_MAN_TARGET);setDyn2(0,i,"",FONT_20B,24);   // one row: caption | value (placeText)
 i=addW(0,K_SLIDER,MA_SLIDER,16,120,288,32,ST_BAR,0);
 // Main113: full travel to the current endpoint (one tap, on release) and held jogs (drive only while held), left -> right
 {const int vids[4]={MA_VFULL_CLOSE,MA_VJOG_CLOSE,MA_VJOG_OPEN,MA_VFULL_OPEN};const int vstr[4]={S_MAN_V_FULL_CLOSE,S_MAN_V_JOG_CLOSE,S_MAN_V_JOG_OPEN,S_MAN_V_FULL_OPEN};
  for(int k=0;k<4;++k){i=addW(0,K_BUTTON,(uint8_t)vids[k],8+k*77,154,73,38,ST_BTN,0);setStr(0,i,vstr[k]);}}
 i=addW(0,K_BUTTON,MA_HOLD,8,kFooterY,kStopX-16,kBtnH,ST_OUTLINE,F_HOLD);setStr(0,i,S_HOLD_START);
 if(!manual_inited_){manual_target_=be_.snapshot().target_mmh2o;manual_inited_=true;}
 manual_target_=safeClamp(manual_target_,0,be_.settings().target_max_mmh2o);
}
// Main113: the status line text of the current / last direct valve operation. Only outcome Endpoint names an endpoint.
static bool valveLine(const Snapshot& s, char* out, size_t cap, bool* warn) {
 const DirectStatus& v=s.valve;
 if(!v.id||v.outcome==DirectOutcome::None)return false;
 char t[16],a[16];ufmt(t,sizeof(t),"%u.%u",(unsigned)(v.drive_ms/1000u),(unsigned)((v.drive_ms%1000u)/100u));
 const unsigned ma=(unsigned)(fabsf(v.end_ma)+.5f);ufmt(a,sizeof(a),"%u.%02u",ma/1000u,(ma%1000u)/10u);
 const bool hold=v.kind==kDkHold,open=v.dir>0;*warn=false;
 switch(v.outcome){
  case DirectOutcome::Active:{char i[16];   // the live measured current (the endpoint is current-based); "--" when not fresh
   if(s.cur_valid&&s.cur_age_ms<=100){const unsigned m=(unsigned)(fabsf(s.current_ma)+.5f);ufmt(i,sizeof(i),"%u.%02u",m/1000u,(m%1000u)/10u);}else ufmt(i,sizeof(i),"--");
   const size_t prefix=v.filtered_trial?ufmt(out,cap,"F %u us  ",unsigned(v.on_us)):0;
   if(prefix<cap)ufmt(out+prefix,cap-prefix,kStrText[hold?(open?S_MV_RUN_JOG_OPEN:S_MV_RUN_JOG_CLOSE):(open?S_MV_RUN_FULL_OPEN:S_MV_RUN_FULL_CLOSE)],t,i);}break;
  case DirectOutcome::Endpoint:ufmt(out,cap,kStrText[v.fully_closed?S_MV_FULLY_CLOSED:open?S_MV_END_OPEN:S_MV_END_CLOSE],a,t);break;
  case DirectOutcome::Released:ufmt(out,cap,kStrText[S_MV_JOG_DONE],t);break;
  case DirectOutcome::TouchLost:ufmt(out,cap,kStrText[S_MV_TOUCH_LOST],t);*warn=true;break;
  case DirectOutcome::Watchdog:ufmt(out,cap,kStrText[S_MV_WATCHDOG],t);*warn=true;break;
  case DirectOutcome::Stopped:ufmt(out,cap,kStrText[hold?S_MV_JOG_STOP:S_MV_STOPPED],t);*warn=!hold;break;
  case DirectOutcome::Fault:ufmt(out,cap,"%s",kStrText[S_MV_FAULT]);*warn=true;break;
  case DirectOutcome::PressureLimit:ufmt(out,cap,"%s",kStrText[S_MV_PLIMIT]);*warn=true;break;
  case DirectOutcome::PressureLost:ufmt(out,cap,"%s",kStrText[S_MV_PLOST]);*warn=true;break;
  case DirectOutcome::OutputRefused:ufmt(out,cap,"%s",kStrText[S_MV_OUTPUT]);*warn=true;break;
  case DirectOutcome::EscapeFailed:{   // Main116 v4: detected, but its escape did not complete: an existing "끝점 미확인" text by its reason, never the endpoint text
   const uint8_t w=s.backoff.why;
   if(v.fully_closed)ufmt(out,cap,"%s",kStrText[w==kBwOff?S_MV_CLOSED_OFF:S_MV_CLOSED_REVERSE]);
   else if(w==kBwDeadline)ufmt(out,cap,kStrText[S_MV_WATCHDOG],t);
   else ufmt(out,cap,"%s",kStrText[w==kBwPressure?S_MV_PLOST:w==kBwNative?S_MV_OUTPUT:w==kBwCurrent?S_MV_FAULT:S_MV_REFUSED]);
   *warn=true;}break;
  default:ufmt(out,cap,"%s",kStrText[S_MV_REFUSED]);*warn=true;break;
 }
 return true;
}
void Ui::updateManual(const Snapshot& snap){
 char n[24],v[32],warnings[96];pressText(n,sizeof(n),snap);setDyn(0,findWidget(0,MA_NUM),n,FONT_D40,10);{int unit=findWidget(0,MA_UNIT),x=20+numeralWidth(n);if(W(0,unit).r.x!=x){TextMetrics oldInk;if(measure(0,unit,0,&oldInk)&&oldInk.any){
   int damage=x-W(0,unit).r.x;if(damage<0)damage=-damage;
   if(damage>oldInk.ink_x1-oldInk.ink_x0)damage=oldInk.ink_x1-oldInk.ink_x0;
   const int dx=x>W(0,unit).r.x?oldInk.ink_x0:oldInk.ink_x1-damage;
   invalidate(rcMake(dx,oldInk.ink_y0,damage,oldInk.ink_y1-oldInk.ink_y0));
  }else invalidate(W(0,unit).r);W(0,unit).r.x=(int16_t)x;}}
 const Settings settings=be_.settings();
 const bool cur=!snap.cur_valid||snap.cur_age_ms>100;
 const bool pressure=!snap.pressure_valid||snap.pressure_age_ms>300;
 const bool nominal=snap.cur_qual==CurrentQual::Nominal&&!settings.ack_current_nominal;
 const bool tuned=settings.spd.valid&&settings.spd_src!=kMsInitial;   // R21A: the selected controller's own tuple
 const bool warning=pressure||cur||!snap.zero_valid||!tuned||nominal||snap.trip_open_blocked||snap.trip_close_blocked||snap.state==RunState::Fault;
 int sid=cur?S_CUR_INVALID:pressure?S_SENSOR_NONE:!snap.zero_valid?S_SR_NOZERO:!tuned?S_PID_SHORT:nominal?S_SR_NOCURRENT:stateStr(snap.state);
 int i=findWidget(0,MA_STATE);setDyn(0,i,kStrText[sid],FONT_12,64);W(0,i).style=warning?ST_WARN:ST_LABEL2;
 {int dot=findWidget(0,100),x=300-fontWidth(FONT_12,kStrText[sid]);if(W(0,dot).r.x!=x){invalidate(W(0,dot).r);W(0,dot).r.x=(int16_t)x;}W(0,dot).style=warning?ST_WARN:ST_LABEL2;}
 // R22J171: the saved tuple of the selected mode: a saved LIMITED model keeps its warning; a user-entered PID says so (not 'identified')
 const bool savedLimited=(snap.model_q&kTqLimited)!=0,user=snap.model_src==kMsUser;
 ufmt(warnings,sizeof(warnings),"%s%s%s%s%s",pressure?"압력 확인  ":"",cur||nominal?"전류 확인  ":"",!snap.zero_valid?"영점 필요  ":"",
  (!tuned?kStrText[S_MAN_FACTORY_P]:savedLimited?"제한 모델(저장됨)  ":user?"사용자 설정 PID  ":""),snap.pend_kind?"접수됨: 준비/대기 중":"");
 if(!warnings[0]&&(snap.trip_open_blocked||snap.trip_close_blocked))ufmt(warnings,sizeof(warnings),"안전 제한 · 방향 확인");
 // Main113: while a direct valve operation runs, and after it until a pressure run starts, the line reports it (warnings stay in the header state)
 bool vwarn=true;
 if(snap.state==RunState::Run)valve_hide_id_=snap.valve.id;
 {char vl[96];bool w=false;if((snap.valve.outcome==DirectOutcome::Active||(snap.valve.id!=valve_hide_id_&&!snap.pend_kind))&&valveLine(snap,vl,sizeof(vl),&w)){ufmt(warnings,sizeof(warnings),"%s",vl);vwarn=w;}}
 i=findWidget(0,MA_CUR);setDyn(0,i,warnings,FONT_12,96);W(0,i).style=vwarn?ST_WARN:ST_LABEL2;
 fmtCm(n,sizeof(n),manual_target_,1);ufmt(v,sizeof(v),"%s",n);setDyn2(0,findWidget(0,MA_TARGET),v,FONT_20B,24);
 i=findWidget(0,MA_SLIDER);float max=settings.target_max_mmh2o;const float ratio=max>0?manual_target_/max:0;W(0,i).val=(int16_t)(safeClamp(ratio,0,1)*1000);
 // a direct valve operation (Jog) keeps the Start label, disabled: a pressure start is never queued behind it
 {const bool direct=snap.state==RunState::Jog;
  i=findWidget(0,MA_HOLD);setStr(0,i,running()&&!direct?S_ST_RUN:snap.state==RunState::Fault?S_HOLD_FAULT:S_HOLD_START);W(0,i).style=running()&&!direct?ST_BTN:ST_OUTLINE;setFlag(0,i,F_DISABLED,running()||snap.state==RunState::Fault);}
 // Main113: the active control is shown ON; a latched direction (no hammer), Open without usable pressure for sensor-dependent routes,
 // a fault, a calibration and a board without output are shown disabled (the engine refuses them regardless)
 {const DirectStatus& v=snap.valve;const bool act=v.outcome==DirectOutcome::Active&&snap.state==RunState::Jog;
  const bool base=snap.state==RunState::Fault||snap.state==RunState::Cal||!snap.output_enabled;
  const bool openBlock=snap.trip_open_blocked||!snap.pressure_valid;
  const int vids[4]={MA_VFULL_CLOSE,MA_VJOG_CLOSE,MA_VJOG_OPEN,MA_VFULL_OPEN};const int8_t vdir[4]={-1,-1,1,1};const uint8_t vkind[4]={kDkTravel,kDkHold,kDkHold,kDkTravel};
  for(int k=0;k<4;++k){const int j=findWidget(0,vids[k]);if(j<0)continue;const bool on=act&&v.dir==vdir[k]&&v.kind==vkind[k];
   setFlag(0,j,F_ON,on);setFlag(0,j,F_DISABLED,!on&&(base||(vdir[k]<0?snap.trip_close_blocked:openBlock)));
   if(on)setFlag(0,j,F_PRESSED,false);}}   // the driving control reads ON, also under the finger (F_PRESSED is visual only)
 graphLiveUpdate(now_);
}
void Ui::actManual(int id){
 if(id==ID_BACK){goBack();return;}
 if(id==MA_TARGET){if(!openEdit(0))return;keypad_direct_=true;openKeypad();return;}
 if(id==MA_HOLD){startResultToast(be_.startManualAt(manual_target_,touch_epoch_));return;}
 // Main113: one ordinary tap (activated on release inside, with the Down's epoch) requests full travel; a held jog is owned by the touch (vjog*)
 if(id==MA_VFULL_CLOSE||id==MA_VFULL_OPEN){uint32_t cmd=touch_epoch_;const StartResult r=be_.valveTravelAt(id==MA_VFULL_OPEN?Dir::Open:Dir::Close,touch_epoch_,&cmd);
  if(r!=StartResult::Ok)startResultToast(r);else valve_hide_id_=0;return;}
 if(id==MA_VJOG_CLOSE||id==MA_VJOG_OPEN)return;
 if(id==MA_SLIDER)return;
 float step=id==MA_MINUS?-1:id==MA_PLUS?1:id==MA_COARSE_MINUS?-10:id==MA_COARSE_PLUS?10:0;
 if(step){manual_target_=safeClamp(manual_target_+step,0,be_.settings().target_max_mmh2o);be_.setTarget(manual_target_);}
}

// Main113 v3: the R22E Settings one-shot valve page (SC_VALVE: open/close 1회 with its RAM duration editor) is removed. Direct valve
// control is the Manual screen's held jogs and full travels; the engine's one-shot Engine::jog stays for the arm-gated Console `jog`.

// ---------------------------------------------------------------- RECORD
void Ui::buildRecord() {
  addHeader(S_RC_TITLE, true);
  const Snapshot& s = be_.snapshot();
  if (rec_mode_ == 0 && s.recording) rec_mode_ = 1;
  int i;
  if (rec_mode_ == 2) {
    i = addW(0, K_LABEL, RC_RESULT, 8, 36, 240, 20, ST_LABEL2, F_LEFT); setStr(0, i, S_RC_RESULT);
    i = addW(0, K_GRAPH, RC_GRAPH, 10, 60, 300, 112, ST_GRAPH, 0);
    graphInit(0, i, G_STATIC);
    graphLoadProgram(be_.program(), false);
    g_.vgrid = true;
    i = addW(0, K_BUTTON, RC_SAVE, 8, kFooterY, 48, kBtnH, ST_PRIMARY, 0); setStr(0, i, S_RC_SAVE);
    i = addW(0, K_BUTTON, RC_AGAIN, 60, kFooterY, 72, kBtnH, ST_BTN, F_FX); setStr(0, i, S_RC_AGAIN);
    i = addW(0, K_BUTTON, RC_DISCARD, 136, kFooterY, 56, kBtnH, ST_BTN, F_FX); setStr(0, i, S_RC_DISCARD);
    return;
  }
  i = addW(0, K_NUMERAL, RC_NUM, 8, 36, 136, 40, ST_NUM, 0); W(0, i).val = 0;
  i = addW(0, K_LABEL, MA_UNIT, 152, 56, 52, 18, ST_LABEL2, F_LEFT); setStr(0, i, S_UNIT_CMH2O12);
  if (rec_mode_ == 1) {
    i = addW(0, K_LABEL, RC_ELAPSED, 8, 82, 240, 24, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_16, 48);
  } else {
    i = addW(0, K_LABEL, RC_HINT1, 8, 80, 304, 20, ST_LABEL2, F_LEFT); setStr(0, i, S_RC_HINT1);
    i = addW(0, K_LABEL, RC_HINT2, 8, 100, 304, 20, ST_LABEL2, F_LEFT); setStr(0, i, S_RC_HINT2);
  }
  i = addW(0, K_GRAPH, RC_GRAPH, 8, 124, 240, 50, ST_GRAPH, 0);
  graphInit(0, i, G_LIVE);
  i = addW(0, K_LABEL, MA_AXMAX, 252, 124, 60, 14, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 12);
  if (rec_mode_ == 1) {
    i = addW(0, K_BUTTON, RC_STOP, 8, kFooterY, kStopX-16, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_RC_STOP);
  } else {
    i = addW(0, K_BUTTON, RC_START, 8, kFooterY, kStopX-16, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_RC_START);
  }
}

void Ui::updateRecord(const Snapshot& s) {
  if (rec_mode_ == 2) return;
  if (s.recording && rec_mode_ != 1) { rec_mode_ = 1; rebuildScreen(); return; }
  if (!s.recording && rec_mode_ == 1) {
    const ProgramData* p = be_.program();
    rec_mode_ = (p && be_.programDirty() && p->meta.source == 0) ? 2 : 0;
    rebuildScreen();
    return;
  }
  char b[48];
  if (slot_new_) {
    char n[16];
    int i = findWidget(0, RC_NUM);
    pressText(n, sizeof(n), s);
    setDyn(0, i, n, FONT_D40, 10);
    W(0, i).style = s.pressure_valid ? ST_NUM : ST_NUM_WARN;
    i = findWidget(0, MA_AXMAX);
    fmtCmShortest(b, sizeof(b), be_.settings().display_max_mmh2o);
    setDyn(0, i, b, FONT_12, 12);
    if (rec_mode_ == 1) {
      char e[16], m[16];
      fmtDs(e, sizeof(e), s.rec_elapsed_ds);
      fmtDs(m, sizeof(m), s.rec_max_ds);
      ufmt(b, sizeof(b), kStrText[S_RC_ELAPSED], e, m);
      setDyn(0, findWidget(0, RC_ELAPSED), b, FONT_16, 48);
    }
  }
  graphLiveUpdate(now_);
}

void Ui::actRecord(int id) {
  switch (id) {
    case ID_BACK:
      if (rec_mode_ == 1) { toastStr(S_T_REC_BUSY); break; }
      if (rec_mode_ == 2 && be_.programDirty()) { openConfirm(CA_DISCARD_BACK, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); break; }
      goBack();
      break;
    case RC_START: {
      if (running()) { toastStr(S_LOCK_TOAST); break; }
      if (be_.programDirty()) { openConfirm(CA_DISCARD_STARTRECORD, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); break; }
      StartResult r = be_.startRecord();
      if (r != StartResult::Ok) { startResultToast(r); break; }
      rec_mode_ = 1;
      rebuildScreen();
      break;
    }
    case RC_STOP: {
      if (be_.stopRecord()) rec_mode_ = 2;
      else { toastStr(S_RC_FAIL); rec_mode_ = 0; }
      rebuildScreen();
      break;
    }
    case RC_SAVE: openSave(); break;
    case RC_AGAIN: openConfirm(CA_DISCARD_AGAIN, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); break;
    case RC_DISCARD: openConfirm(CA_DISCARD_RECORD, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); break;
    default: break;
  }
}

}  // namespace pc
