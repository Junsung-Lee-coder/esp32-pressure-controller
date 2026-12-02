// ui_screens_b.cpp -- program list, program detail, program run, create hub, editor entry/exit
#include "pc_ui.h"
#include "ui_numfmt.h"
#include "ui_util.h"
#include "ui_ids.h"
#include <string.h>
#include <stdio.h>

namespace pc {
using namespace ui;

// ---------------------------------------------------------------- PROGRAM LIST
// Main124h layout (320x240): header 0..32 (Back, 프로그램, 새 폴더, 새 파일) | action row 36..68 (프로그램 만들기 / 기록, moved from the
// 설정 hub) | path 70..86 | three rows 88..184 (32 each; scroll bar x 316 over the same band; swipe band = the rows) | footer 196..232.
// The state messages (SD 없음 / 읽기 오류 / 빈 목록) and 다시 확인 sit inside the row band. kPlRows / kPlRowY / kPlRowH are in pc_ui.h.
void Ui::listPath(char* out, int cap, const char* name) const {
  if (list_dir_[0]) ufmt(out, (size_t)cap, "%s/%s", list_dir_, name);
  else ufmt(out, (size_t)cap, "%s", name);
}

void Ui::listReload() {
  list_n_ = 0; list_total_ = 0; list_err_ = 0; list_sel_ = -1;
  const Snapshot& s = be_.snapshot();
  list_sd_ = s.sd_present;
  if (!s.sd_present) { list_err_ = 1; return; }
  int total = 0;
  int n = be_.listPrograms(list_dir_, scroll_offset_, list_, kPlRows, &total);
  if (n < 0) { list_err_ = 2; return; }
  if (n > kPlRows) n = kPlRows;
  if (n == 0 && total > 0 && scroll_offset_ > 0) {         // page vanished (files deleted): go to the last page
    scroll_offset_ = total>kPlRows?total-kPlRows:0;
    n = be_.listPrograms(list_dir_, scroll_offset_, list_, kPlRows, &total);
    if (n < 0) { list_err_ = 2; return; }
    if (n > kPlRows) n = kPlRows;
  }
  list_n_ = n; list_total_ = total;
}

void Ui::buildProgList(){
 addHeader(S_PL_TITLE,true,88);
 int i=addW(0,K_BUTTON,PL_NEWFOLDER,160,0,72,32,ST_SMALL,0);setStr(0,i,S_NEW_FOLDER);
 i=addW(0,K_BUTTON,PL_NEWFILE,240,0,72,32,ST_SMALL,0);setStr(0,i,S_NEW_FILE);
 i=addW(0,K_BUTTON,PL_CREATE,8,36,148,32,ST_OUTLINE,0);setStr(0,i,S_MENU_CREATE);   // Main124h action row
 i=addW(0,K_BUTTON,PL_RECORD,164,36,148,32,ST_BTN,0);setStr(0,i,S_MENU_RECORD);
 i=addW(0,K_LABEL,PL_PATH,8,70,304,18,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_12,64);
 for(int j=0;j<kPlRows;++j){i=addW(0,K_ROW,(uint8_t)(PL_ROW0+j),8,kPlRowY+kPlRowH*j,304,kPlRowH,ST_BROWSER,F_HIDDEN);setDyn(0,i,"",FONT_14,48);setDyn2(0,i,"",FONT_12,12);}
 i=addW(0,K_LABEL,PL_PAGE,316,kPlRowY,2,kPlRows*kPlRowH,ST_RULE,F_HIDDEN);
 i=addW(0,K_LABEL,PL_MSG2,316,kPlRowY,2,kPlRowH,ST_PRIMARY,F_HIDDEN);
 i=addW(0,K_LABEL,PL_MSG1,8,kPlRowY+4,304,24,ST_WARN,F_HIDDEN);setStr(0,i,S_PL_EMPTY);
 i=addW(0,K_BUTTON,PL_RECHECK,88,kPlRowY+40,144,40,ST_BTN,F_HIDDEN);setStr(0,i,S_PL_RECHECK);
 static const int ids[3]={PL_PARENT,PL_EDIT,PL_RUN};static const int labels[3]={S_UPFOLDER,S_PD_EDIT,S_PD_RUN};
 for(int j=0;j<3;++j){i=addW(0,K_BUTTON,(uint8_t)ids[j],8+104*j,kFooterY,96,kBtnH,j==2?ST_PRIMARY:ST_BTN,0);setStr(0,i,labels[j]);}
 listReload();
}
void Ui::updateProgList(const Snapshot& snap){
 if(snap.sd_present!=list_sd_)listReload();
 char b[80];ufmt(b,sizeof(b),"/pc%s%s",list_dir_[0]?"/":"",list_dir_);setDyn(0,findWidget(0,PL_PATH),b,FONT_12,64);
 for(int j=0;j<kPlRows;++j){int i=findWidget(0,PL_ROW0+j);setFlag(0,i,F_HIDDEN,j>=list_n_);if(j>=list_n_)continue;
  char file[36];ufmt(file,sizeof(file),"%s%s",list_[j].name,list_[j].is_dir?"":".pcp");fitInto(b,sizeof(b),file,FONT_14,246);setDyn(0,i,b,FONT_14,48);setDyn2(0,i,"",FONT_12,12);W(0,i).val=list_[j].is_dir?1:0;setFlag(0,i,F_SEL,j==list_sel_);
 }
 bool overflow=list_total_>kPlRows;int thumb=findWidget(0,PL_MSG2);setFlag(0,findWidget(0,PL_PAGE),F_HIDDEN,!overflow);setFlag(0,thumb,F_HIDDEN,!overflow);
 if(overflow){const int track=kPlRows*kPlRowH;int h=track*kPlRows/list_total_;if(h<12)h=12;int off=scroll_offset_;if(off>list_total_-kPlRows)off=list_total_-kPlRows;if(off<0)off=0;
  int y=kPlRowY+(track-h)*off/(list_total_-kPlRows);if(W(0,thumb).r.y!=y||W(0,thumb).r.h!=h){invalidate(W(0,thumb).r);W(0,thumb).r.y=(int16_t)y;W(0,thumb).r.h=(int16_t)h;}}
 bool empty=list_n_==0;int i=findWidget(0,PL_MSG1);setFlag(0,i,F_HIDDEN,!empty);setStr(0,i,list_err_==1?S_PL_SD1:list_err_==2?S_PL_ERR1:S_PL_EMPTY);
 setFlag(0,findWidget(0,PL_RECHECK),F_HIDDEN,!list_err_);setFlag(0,findWidget(0,PL_PARENT),F_DISABLED,!list_dir_[0]);
 const bool locked=running();
 for(int j=0;j<kPlRows;++j){const int row=findWidget(0,PL_ROW0+j);setFlag(0,row,F_LOCKED,locked);setFlag(0,row,F_DISABLED,locked);}
 setLock(0,findWidget(0,PL_CREATE),locked);setLock(0,findWidget(0,PL_RECORD),locked);   // Main124h: as the former 설정 hub cells (needs_stop)
 bool selected=list_sel_>=0&&list_sel_<list_n_&&!list_[list_sel_].is_dir;
 setFlag(0,findWidget(0,PL_EDIT),F_DISABLED,!selected);setFlag(0,findWidget(0,PL_RUN),F_DISABLED,!selected);
 setFlag(0,findWidget(0,PL_NEWFOLDER),F_DISABLED,!snap.sd_present||list_dir_[0]);setFlag(0,findWidget(0,PL_NEWFILE),F_DISABLED,!snap.sd_present);
}

void Ui::openProgramPath(const char* name) {
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  char path[kPathMax + kNameMax + 4];
  listPath(path, sizeof(path), name);
  FileResult r = be_.loadProgram(path);
  if (r != FileResult::Ok) { fileResultToast(r); return; }
  strncpy(loaded_name_, name, sizeof(loaded_name_) - 1); loaded_name_[sizeof(loaded_name_) - 1] = 0;
  strncpy(loaded_dir_, list_dir_, sizeof(loaded_dir_) - 1); loaded_dir_[sizeof(loaded_dir_) - 1] = 0;
  toastStr(S_T_LOADED);
  if(pending_route_==1){const ProgramData* p=be_.program();pending_route_=0;enterEditor(p&&p->meta.source==2?SC_WAVE:SC_KNOT,false);}
  else{int route=pending_route_;pending_route_=0;gotoScreen(route==2?SC_PROGRUN:SC_PROGDETAIL,true);
   // R22J142 : the explicit open of a program to its run screen aligns to its start pressure (no clock, no Start);
   // the touch's epoch vetoes it when a STOP landed during the load
   if(route==2){const StartResult a=be_.alignProgramAt(touch_epoch_);if(a!=StartResult::Ok)startResultToast(a);}}
  // gotoScreen() cleared the toast area ownership only for layer 0; keep the toast layer as is
}

void Ui::actProgList(int id){
 if(id==ID_BACK){goBack();return;}
 if(id==PL_PARENT){list_dir_[0]=0;scroll_offset_=0;listReload();return;}
 if(id==PL_RECHECK){scroll_offset_=0;listReload();return;}
 if(id==PL_NEWFOLDER||id==PL_NEWFILE){name_action_=id==PL_NEWFOLDER?1:2;openKeyboard("");return;}
 // Main124h: the existing 프로그램 만들기 / 기록 screens (same targets and stop rule as the former 설정 hub cells; nothing starts here --
 // the create hub opens no editor by itself and 기록 waits for its own explicit start). Back on them returns here (navigation stack).
 if(id==PL_CREATE||id==PL_RECORD){if(running()){toastStr(S_LOCK_TOAST);return;}gotoScreen(id==PL_CREATE?SC_CREATE:SC_RECORD,true);return;}
 const int lastRow=PL_ROW0+kPlRows-1;
 int row=id>=PL_ROW0&&id<=lastRow?id-PL_ROW0:list_sel_;
 if(row<0||row>=list_n_)return;
 if(id>=PL_ROW0&&id<=lastRow&&list_sel_!=row){list_sel_=row;return;}
 list_sel_=row;const ProgramEntry& item=list_[row];
 if(item.is_dir){if(list_dir_[0]){fileResultToast(FileResult::BadName);return;}strncpy(list_dir_,item.name,sizeof(list_dir_)-1);scroll_offset_=0;listReload();return;}
 pending_route_=id==PL_EDIT?1:id==PL_RUN?2:0;
 strncpy(pending_name_,item.name,sizeof(pending_name_)-1);pending_name_[sizeof(pending_name_)-1]=0;
 if(be_.programDirty()){openConfirm(CA_DISCARD_LOAD,S_CF_DISCARD_TITLE,nullptr,S_CF_DISCARD_MSG,S_DISCARD,S_CANCEL);return;}
 openProgramPath(pending_name_);
}

// ---------------------------------------------------------------- PROGRAM DETAIL
static void rangeOf(const ProgramData* p, float* lo, float* hi) {
  *lo = 0; *hi = 0;
  if (!p || p->count < 2 || p->count > kMaxKnots) return;
  *lo = 1e30f; *hi = -1e30f;
  for (int i = 0; i < p->count; i++) { if (p->pressure[i] < *lo) *lo = p->pressure[i]; if (p->pressure[i] > *hi) *hi = p->pressure[i]; }
}

void Ui::buildProgDetail() {
  addHeader(S_PD_TITLE, true);
  int i = addW(0, K_LABEL, PD_NAME, 8, 34, 304, 24, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_16B, 40);
  i = addW(0, K_LABEL, PD_INFO1, 8, 60, 304, 20, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_14, 64);
  i = addW(0, K_LABEL, PD_INFO2, 8, 80, 304, 20, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_14, 64);
  i = addW(0, K_GRAPH, PD_GRAPH, 10, 108, 300, 64, ST_GRAPH, 0);
  graphInit(0, i, G_STATIC);
  graphLoadProgram(be_.program(), false);
  i = addW(0, K_BUTTON, PD_RUN, 8, kFooterY, 100, kBtnH, ST_PRIMARY, 0); setStr(0, i, S_PD_RUN);
  i = addW(0, K_BUTTON, PD_EDIT, 112, kFooterY, 56, kBtnH, ST_BTN, 0); setStr(0, i, S_PD_EDIT);
  i = addW(0, K_BUTTON, PD_DEL, 172, kFooterY, 56 - 0, kBtnH, ST_BTN, F_FX); setStr(0, i, S_PD_DELETE);
  W(0, i).r.w = 52;
}

void Ui::updateProgDetail(const Snapshot&) {
  const ProgramData* p = be_.program();
  if (!p) { goBack(); return; }
  char a[24], b2[24], buf[72];
  fmtDs(a, sizeof(a), p->meta.duration_ds);
  fmtDs(b2, sizeof(b2), p->meta.delay_ds);
  { char nm[48]; fitInto(nm, sizeof(nm), p->meta.name[0] ? p->meta.name : loaded_name_, FONT_16B, 296); setDyn(0, findWidget(0, PD_NAME), nm, FONT_16B, 40); }
  ufmt(buf, sizeof(buf), kStrText[S_PD_TIMES], a, b2);
  setDyn(0, findWidget(0, PD_INFO1), buf, FONT_14, 64);
  float lo, hi;
  rangeOf(p, &lo, &hi);
  fmtCm(a, sizeof(a), lo, 0); fmtCm(b2, sizeof(b2), hi, 0);   // Main118: cmH2O text, same whole-mm rounding
  char src[40], rg[40];
  if (p->meta.source == 1) ufmt(src, sizeof(src), kStrText[S_PD_SRC_KNOT], (int)p->meta.knot_count);
  else if (p->meta.source == 2) ufmt(src, sizeof(src), "%s", kStrText[S_PD_SRC_WAVE]);
  else ufmt(src, sizeof(src), "%s", kStrText[S_PD_SRC_REC]);
  ufmt(rg, sizeof(rg), kStrText[S_PD_RANGE], a, b2);
  ufmt(buf, sizeof(buf), "%s · %s", src, rg);
  setDyn(0, findWidget(0, PD_INFO2), buf, FONT_14, 72);
  const bool run = running();
  setLock(0, findWidget(0, PD_EDIT), run);
  setLock(0, findWidget(0, PD_DEL), run);
}

void Ui::actProgDetail(int id) {
  switch (id) {
    case ID_BACK: goBack(); break;
    case PD_RUN: { gotoScreen(SC_PROGRUN, true); const StartResult a = be_.alignProgramAt(touch_epoch_); if (a != StartResult::Ok) startResultToast(a); break; }   // R22J142
    case PD_EDIT: {
      const ProgramData* p = be_.program();
      if (!p) { toastStr(S_T_NO_PROGRAM); break; }
      enterEditor(p->meta.source == 2 ? SC_WAVE : SC_KNOT, false);
      break;
    }
    case PD_DEL: {
      char msg[80];
      ufmt(msg, sizeof(msg), kStrText[S_PD_DEL_MSG], loaded_name_);
      strncat(msg, "\n", sizeof(msg) - strlen(msg) - 1);
      strncat(msg, kStrText[S_CF_DEL_MSG], sizeof(msg) - strlen(msg) - 1);
      openConfirm(CA_DELETE, S_CF_DEL_TITLE, msg, -1, S_DELETE, S_CANCEL);
      break;
    }
    default: break;
  }
}

// ---------------------------------------------------------------- PROGRAM RUN
void Ui::buildProgRun(){
 addHeader(S_PR_TITLE,true,144);
 int i=addW(0,K_LABEL,PR_PHASE,236,4,76,24,ST_LABEL2,F_RIGHT);setStr(0,i,S_PH_READY);
 i=addW(0,K_DOT,100,244,13,6,6,ST_LABEL2,0);
 i=addW(0,K_LABEL,PR_NAME,40,32,272,18,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_14,64);
 i=addW(0,K_NUMERAL,PR_NUM,12,62,136,44,ST_NUM,F_LEFT);W(0,i).val=0;setDyn(0,i,"",FONT_D40,10);
 i=addW(0,K_LABEL,PR_TARGET,190,68,72,36,ST_LABEL,F_RIGHT);setDyn(0,i,"",FONT_16B,24);   // Main118: "1000.0" cm next to the 6-char numeral + unit
 i=addW(0,K_LABEL,80,100,84,64,16,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_LABEL,81,266,84,46,16,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_LABEL,PR_TLAB,12,50,136,14,ST_LABEL2,F_LEFT);setPtr(0,i,"현재 압력",FONT_12);
 i=addW(0,K_LABEL,PR_TEND,176,50,136,14,ST_LABEL2,F_RIGHT);setStr(0,i,S_MAN_TARGET);
 i=addW(0,K_LABEL,PR_LOCK,146,104,92,14,ST_HOME_OK,F_LEFT);setStr(0,i,S_PLOT_MEASURED);
 i=addW(0,K_LABEL,PR_ARM,240,104,72,14,ST_HOME_TARGET,F_LEFT);setStr(0,i,S_PLOT_TARGET);
 i=addW(0,K_LABEL,PR_ARMNOTE,4,118,30,16,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_12,40);
 i=addW(0,K_GRAPH,PR_GRAPH,36,118,272,56,ST_GRAPH,0);graphInit(0,i,G_PROG);graphLoadProgram(be_.program(),false);
 i=addW(0,K_LABEL,82,8,156,26,16,ST_LABEL2,F_RIGHT);setPtr(0,i,"0",FONT_12);
 i=addW(0,K_LABEL,83,228,174,84,16,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_12,24);
 i=addW(0,K_LABEL,PR_TIME,12,174,208,18,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_14,64);
 i=addW(0,K_BUTTON,PR_HOLD,8,kFooterY,kStopX-16,kBtnH,ST_OUTLINE,F_HOLD);setStr(0,i,S_PR_START);
}
void Ui::updateProgRun(const Snapshot& snap){
 const ProgramData* p=be_.program();char b[72],v[24],duration[24];
 setDyn(0,findWidget(0,PR_NAME),p?p->meta.name:"",FONT_14,64);
 fmtCmShortest(v,sizeof(v),g_.ymax4/4.0f);setDyn(0,findWidget(0,PR_ARMNOTE),v,FONT_12,40);
 bool active=snap.phase==ProgPhase::Running||snap.phase==ProgPhase::Delay,done=snap.phase==ProgPhase::Done;
 // R22J142: alignment / re-prepared t = 0 (clock 0), the natural-end hold (clock frozen, live feedback); provisional model
 const bool align=snap.prog_life==kPlAlign||snap.prog_life==kPlRearm,hold=snap.prog_life==kPlEndHold;
 const bool lim=(snap.model_q&kTqLimited)!=0;   // R22J171: the saved LIMITED model in use
 const int ph=active?S_PH_RUNNING:hold?S_PH_HOLD:align?S_PH_ALIGN:done?S_PH_DONE:S_PH_READY;
 int i=findWidget(0,PR_PHASE);setStr(0,i,ph);W(0,i).style=active||align||hold?ST_HOME_OK:ST_LABEL2;
 fmtCm(v,sizeof(v),snap.pressure_mmh2o,0);setDyn(0,findWidget(0,PR_NUM),snap.pressure_valid?v:"--",FONT_D40,10);
 {int unit=findWidget(0,80),x=20+numeralWidth(snap.pressure_valid?v:"--");if(W(0,unit).r.x!=x){TextMetrics oldInk;if(measure(0,unit,0,&oldInk)&&oldInk.any){
   int damage=x-W(0,unit).r.x;if(damage<0)damage=-damage;
   if(damage>oldInk.ink_x1-oldInk.ink_x0)damage=oldInk.ink_x1-oldInk.ink_x0;
   const int dx=x>W(0,unit).r.x?oldInk.ink_x0:oldInk.ink_x1-damage;
   invalidate(rcMake(dx,oldInk.ink_y0,damage,oldInk.ink_y1-oldInk.ink_y0));
  }else invalidate(W(0,unit).r);W(0,unit).r.x=(int16_t)x;}}
 {int dot=findWidget(0,100),x=300-fontWidth(FONT_14,kStrText[ph]);if(W(0,dot).r.x!=x){invalidate(W(0,dot).r);W(0,dot).r.x=(int16_t)x;}W(0,dot).style=active||align||hold?ST_HOME_OK:ST_LABEL2;}
 if(active||align||hold)fmtCm(v,sizeof(v),snap.target_mmh2o,0);else strcpy(v,"—");setDyn(0,findWidget(0,PR_TARGET),v,FONT_16B,24);
 fmtDs(v,sizeof(v),active||done?snap.elapsed_ds:0);fmtDs(duration,sizeof(duration),p?p->meta.duration_ds:0);
 if(align)ufmt(b,sizeof(b),"%s",kStrText[lim?S_PR_ALIGN_LIM:S_PR_ALIGN]);
 else if(hold)ufmt(b,sizeof(b),"%s",kStrText[lim?S_PR_ENDHOLD_LIM:S_PR_ENDHOLD]);else if(snap.pend_kind==2||snap.pend_kind==4)ufmt(b,sizeof(b),"%s",kStrText[S_SR_PENDING]);
 else ufmt(b,sizeof(b),kStrText[active&&lim?S_RUN_ELAPSED_LIM:S_RUN_ELAPSED],v,duration);
 setDyn(0,findWidget(0,PR_TIME),b,FONT_14,64);ufmt(b,sizeof(b),"%s초",duration);setDyn(0,findWidget(0,83),b,FONT_12,24);
 // the Start hold while aligned / re-prepared or preparing; the end hold's tap 확인 (re-prepare t = 0, never a Start)
 const bool startable=!active&&!hold&&(!running()||align);
 i=findWidget(0,PR_HOLD);setStr(0,i,active?S_ST_RUN:hold?S_PR_ACK:done?S_RUN_DONE:S_PR_START);setFlag(0,i,F_DISABLED,(!startable&&!hold&&!done)||snap.state==RunState::Fault||!p);setFlag(0,i,F_HOLD,!done&&!hold);W(0,i).style=active?ST_BTN:ST_OUTLINE;
 graphProgUpdate(snap);
}
void Ui::actProgRun(int id){
 if(id==ID_BACK){goBack();return;}
 if(id!=PR_HOLD)return;
 const Snapshot snap=be_.snapshot();
 // R22J142: the end hold's 확인 acknowledges only within the lifecycle state the touch saw at its Down (re-prepares t = 0, never a Start)
 if(snap.prog_life==kPlEndHold){if(!be_.ackProgramDoneAt(touch_epoch_,touch_serial_))startResultToast(StartResult::Busy);return;}
 if(snap.phase==ProgPhase::Done){if(!be_.clearExecutionAt(touch_epoch_))startResultToast(StartResult::Busy);return;}
 if(snap.prog_serial!=touch_serial_){startResultToast(StartResult::Busy);return;}   // R22J142: a touch held across a lifecycle change is not a Start
 startResultToast(be_.startProgramAt(touch_epoch_));
}

// ---------------------------------------------------------------- CREATE HUB + EDITOR ENTRY
void Ui::buildCreate() {
  addHeader(S_CR_TITLE, true);
  int i = addW(0, K_BUTTON, CR_KNOT, 8, 40, 148, 64, ST_BTN, F_WRAP); setStr(0, i, S_CR_KNOT);
  i = addW(0, K_LABEL, CR_KNOT + 20, 8, 106, 148, 36, ST_LABEL2, F_LEFT | F_WRAP); setStr(0, i, S_CR_KNOT_D);
  i = addW(0, K_BUTTON, CR_WAVE, 164, 40, 148, 64, ST_BTN, F_WRAP); setStr(0, i, S_CR_WAVE);
  i = addW(0, K_LABEL, CR_WAVE + 20, 164, 106, 148, 36, ST_LABEL2, F_LEFT | F_WRAP); setStr(0, i, S_CR_WAVE_D);
  i = addW(0, K_LABEL, CR_NOTE, 8, 148, 304, 24, ST_LABEL2, F_LEFT); setStr(0, i, S_CR_NOTE);
}

void Ui::updateCreate(const Snapshot&) {
  const bool run = running();
  setLock(0, findWidget(0, CR_KNOT), run);
  setLock(0, findWidget(0, CR_WAVE), run);
}

void Ui::actCreate(int id) {
  switch (id) {
    case ID_BACK: goBack(); break;
    case CR_KNOT: case CR_WAVE: {
      const int sc = (id == CR_KNOT) ? SC_KNOT : SC_WAVE;
      if (be_.programDirty()) openConfirm(id == CR_KNOT ? CA_DISCARD_NEW_KNOT : CA_DISCARD_NEW_WAVE, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP);
      else enterEditor(sc, true);
      break;
    }
    default: break;
  }
}

void Ui::enterEditor(int sc, bool fresh) {
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  editor_fresh_ = fresh;
  if (fresh) {
    be_.discardProgram();
    ProgramData* p = be_.editProgram();
    if (!p) { toastStr(S_SR_BAD); return; }
    const float tmax = be_.settings().target_max_mmh2o;
    const float dflt = tmax < 100.0f ? tmax : 100.0f;
    ProgramMeta& m = p->meta;
    memset(m.name, 0, sizeof(m.name));
    m.duration_ds = 600; m.delay_ds = 0;
    if (sc == SC_KNOT) {
      m.source = 1; m.start_hour = 12; m.dir = 1; m.travel_deg = 360; m.smooth_pct = 0;
      m.knot_count = (uint8_t)knotCountForTravel(360);
      for (int k = 0; k < kMaxKnots; k++) m.knots[k] = (k < m.knot_count) ? dflt : 0.0f;
    } else {
      m.source = 2; m.knot_count = 0;
      m.wave_lo = 0; m.wave_hi = dflt; m.wave_start_clock = 12.0f; m.wave_end_clock = 6.0f; m.wave_dir = 1; m.wave_support = 0;
    }
    be_.rebuildProgram();
  }
  gotoScreen(sc, true);
}

}  // namespace pc
