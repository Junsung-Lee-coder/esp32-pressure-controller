// ui_screens_c.cpp -- settings hub, pressure zero, pairing, touch calibration, info, help
#include "pc_ui.h"
#include "ui_numfmt.h"
#include "ui_util.h"
#include "pc_touchcal.h"
#include "pc_touch_store.h"
#include "ui_ids.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

namespace pc {
using namespace ui;

// ---------------------------------------------------------------- SETTINGS HUB
// Ui::buildSettings moved to ui_settings322.cpp (R322 hub)

// Ui::updateSettings moved to ui_settings322.cpp (R322 hub)

// Ui::actSettings moved to ui_settings322.cpp (R322 hub)

// ---------------------------------------------------------------- PRESSURE ZERO
void Ui::buildCalPress() {
 addHeader(S_CP_TITLE,true);
 int i=addW(0,K_LABEL,CP_STATE,12,34,296,18,ST_LABEL2,F_LEFT);setStr(0,i,S_CP_STATE_NO);W(0,i).font=FONT_12;
 i=addW(0,K_LABEL,80,12,58,296,20,ST_LABEL,F_LEFT);setPtr(0,i,"현재 압력",FONT_14);
 i=addW(0,K_LABEL,81,12,80,140,32,ST_LABEL,F_LEFT);setDyn(0,i,"",FONT_20B,24);
 i=addW(0,K_LABEL,82,156,88,100,20,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_FILL,83,12,116,296,1,ST_RULE,0);
 i=addW(0,K_LABEL,CP_INTRO,12,120,296,56,ST_LABEL2,F_LEFT|F_WRAP);setStr(0,i,S_CP_INTRO);W(0,i).font=FONT_12;
 i=addW(0,K_BAR,CP_BAR,12,170,296,6,ST_BAR,F_HIDDEN);
 i=addW(0,K_LABEL,CP_MSG,12,142,296,20,ST_LABEL,F_LEFT|F_HIDDEN);setDyn(0,i,"",FONT_14,64);
 i=addW(0,K_LABEL,CP_MSG2,12,176,296,14,ST_WARN,F_LEFT);setDyn(0,i,"",FONT_12,80);
 i=addW(0,K_BUTTON,CP_START,8,kFooterY,kStopX-16,kBtnH,ST_PRIMARY,F_FX);setStr(0,i,S_CP_START);
 i=addW(0,K_BUTTON,CP_CANCEL,8,kFooterY,kStopX-16,kBtnH,ST_BTN,F_FX|F_HIDDEN);setStr(0,i,S_CP_CANCEL);
}
void Ui::updateCalPress(const Snapshot& s) {
  const CalStatus& c = be_.cal();
  const bool mine = (c.kind == CalKind::PressureZero);
  const bool runC = mine && c.phase == CalPhase::Running;
  char b[96], v[24];
  fmtCm(v,sizeof(v),s.pressure_mmh2o,1);setDyn(0,findWidget(0,81),s.pressure_valid?v:"—",FONT_20B,24);{int unit=findWidget(0,82),x=20+fontWidth(FONT_20B,s.pressure_valid?v:"—");if(W(0,unit).r.x!=x){invalidate(W(0,unit).r);W(0,unit).r.x=(int16_t)x;}}
  setFlag(0,findWidget(0,CP_INTRO),F_HIDDEN,mine&&c.phase!=CalPhase::Idle);
  setFlag(0,findWidget(0,CP_MSG),F_HIDDEN,!mine||c.phase==CalPhase::Idle);
  setFlag(0,findWidget(0,CP_START),F_HIDDEN,runC);
  setStr(0, findWidget(0, CP_STATE), s.zero_valid ? S_CP_STATE_OK : S_CP_STATE_NO);
  int i = findWidget(0, CP_BAR);
  setFlag(0, i, F_HIDDEN, !(runC || (mine && c.phase == CalPhase::Done)));
  W(0, i).val = (int16_t)(runC && c.total ? (int)c.progress * 1000 / c.total : (mine && c.phase == CalPhase::Done ? 1000 : 0));
  const int mi = findWidget(0, CP_MSG), m2 = findWidget(0, CP_MSG2);
  b[0] = 0;
  if (runC) { ufmt(b, sizeof(b), kStrText[S_CP_PROGRESS], (int)c.progress, (int)c.total); setDyn(0, mi, b, FONT_14, 64); W(0, mi).style = ST_LABEL; setDyn(0, m2, c.msg ? c.msg : "", FONT_12, 80); }
  else if (mine && c.phase == CalPhase::Done) {
    fmtFixed(v, sizeof(v), c.result, 1);
    ufmt(b, sizeof(b), kStrText[S_CP_RESULT], v);
    setDyn(0, mi, b, FONT_14, 64); W(0, mi).style = ST_LABEL; setDyn(0, m2, c.msg ? c.msg : "", FONT_12, 80);
  } else if (mine && c.phase == CalPhase::Failed) {
    setStr(0, mi, S_CP_FAILED); W(0, mi).style = ST_WARN; setDyn(0, m2, c.msg ? c.msg : "", FONT_12, 80);
  } else { setDyn(0, mi, "", FONT_14, 64); setDyn(0, m2, "", FONT_12, 80); }
  const bool lock = running() && !runC;
  i = findWidget(0, CP_START);
  setStr(0, i, (mine && (c.phase == CalPhase::Done || c.phase == CalPhase::Failed)) ? S_CP_AGAIN : S_CP_START);
  setFlag(0, i, F_DISABLED, lock || runC || s.state == RunState::Fault);
  setFlag(0, i, F_LOCKED, lock);
  setFlag(0, findWidget(0, CP_CANCEL), F_HIDDEN, !runC);
}

void Ui::actCalPress(int id) {
  switch (id) {
    case ID_BACK: if (be_.cal().kind == CalKind::PressureZero && be_.cal().phase == CalPhase::Running) be_.cancelCal(); goBack(); break;
    case CP_START: {
      if (running()) { toastStr(S_T_CAL_WAIT); break; }
      StartResult r = be_.startCalAt(CalKind::PressureZero, touch_epoch_);   // explicit start button only
      if (r != StartResult::Ok) startResultToast(r);
      break;
    }
    case CP_CANCEL: be_.cancelCal(); break;
    default: break;
  }
}

// ---------------------------------------------------------------- PAIRING
void Ui::buildPair() {
  addHeader(S_PA_TITLE, true);
  int overline=addW(0,K_LABEL,80,12,62,296,16,ST_LABEL2,F_LEFT);
#ifdef PC_USE_BLE
  setPtr(0,overline,"Bluetooth LE",FONT_12);
#else
  setPtr(0,overline,"ESP-NOW",FONT_12);
#endif
  int i = addW(0, K_LABEL, PA_RESULT, 12, 54, 296, 24, ST_LABEL, F_LEFT | F_HIDDEN); setStr(0, i, S_PA_DONE);
  i = addW(0, K_LABEL, PA_STATUS, 12, 80, 296, 32, ST_LABEL, F_LEFT); setStr(0, i, S_PA_UNPAIRED);
  i = addW(0, K_LABEL, PA_NOTE, 12, 118, 296, 56, ST_LABEL2, F_LEFT | F_WRAP); setStr(0, i, S_PA_NOTE_UNPAIRED);
  i = addW(0, K_LABEL, PA_LEFT, 8, 120, 304, 24, ST_LABEL, F_LEFT | F_HIDDEN); setDyn(0, i, "", FONT_16B, 32);
  i = addW(0, K_LABEL, PA_SASTITLE, 8, 34, 304, 18, ST_LABEL2, F_HIDDEN); setStr(0, i, S_PA_SAS_TITLE);
  const int A = fontGlyph(FONT_D40, '0').adv > 0 ? fontGlyph(FONT_D40, '0').adv : 24;
  i = addW(0, K_NUMERAL, PA_SAS, (kScreenW - 7 * A) / 2, 54, 7 * A, 48, ST_NUM, F_HIDDEN); W(0, i).val = 2; setDyn(0, i, "", FONT_D40, 10);
  i = addW(0, K_LABEL, PA_WARN, 8, 108, 304, 40, ST_WARN, F_WRAP | F_HIDDEN); setStr(0, i, S_PA_SAS_WARN);
  i = addW(0, K_BUTTON, PA_OPEN, 8, kFooterY, 304, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_PA_OPEN);
  i = addW(0, K_BUTTON, PA_UNPAIR, 8, kFooterY, 304, kBtnH, ST_BTN, F_FX | F_HIDDEN); setStr(0, i, S_PA_UNPAIR);
  i = addW(0, K_BUTTON, PA_CANCEL, 8, kFooterY, 100, kBtnH, ST_BTN, F_FX | F_HIDDEN); setStr(0, i, S_PA_CANCEL);
  i = addW(0, K_BUTTON, PA_MATCH, 8, kFooterY, 100, kBtnH, ST_PRIMARY, F_FX | F_HIDDEN); setStr(0, i, S_PA_MATCH);
  i = addW(0, K_BUTTON, PA_NOMATCH, 112, kFooterY, 100, kBtnH, ST_BTN, F_FX | F_HIDDEN); setStr(0, i, S_PA_NOMATCH);
}

void Ui::updatePair(const Snapshot&) {
  const RemoteStatus& r = be_.remote();
  const bool sas = r.sas_ready && r.sas[0];
  const bool waiting = r.window_open && !sas;
  const bool idle = !sas && !waiting;
  setFlag(0,findWidget(0,80),F_HIDDEN,sas);
  char b[32];
  // result of the last pairing attempt (only when idle)
  int res = -1;
  if (idle) {
    switch (r.last) {
      case PairEvent::Done: res = S_PA_DONE; break;
      case PairEvent::Failed: res = S_PA_FAIL; break;
      case PairEvent::Timeout: res = S_PA_TIMEOUT; break;
      case PairEvent::Rejected: res = S_PA_REJECT; break;
      case PairEvent::Unpaired: res = S_PA_UNPAIRED_DONE; break;
      default: break;
    }
  }
  setFlag(0,findWidget(0,80),F_HIDDEN,sas||res>=0);
  int i = findWidget(0, PA_RESULT);
  setFlag(0, i, F_HIDDEN, res < 0);
  if (res >= 0) { setStr(0, i, res); W(0, i).style = (r.last == PairEvent::Done || r.last == PairEvent::Unpaired) ? ST_LABEL : ST_WARN; }
  i = findWidget(0, PA_STATUS);
  setFlag(0, i, F_HIDDEN, sas);
  if (waiting) setStr(0, i, S_PA_WINDOW);
  else setStr(0, i, r.paired ? S_PA_PAIRED : S_PA_UNPAIRED);
  i = findWidget(0, PA_NOTE);
  setFlag(0, i, F_HIDDEN, !idle);
  setStr(0, i, r.paired ? S_PA_NOTE_PAIRED : S_PA_NOTE_UNPAIRED);
  i = findWidget(0, PA_LEFT);
  setFlag(0, i, F_HIDDEN, !waiting);
  ufmt(b, sizeof(b), kStrText[S_PA_LEFT], (int)r.window_left_s);
  setDyn(0, i, b, FONT_16B, 32);
  // SAS block
  setFlag(0, findWidget(0, PA_SASTITLE), F_HIDDEN, !sas);
  setFlag(0, findWidget(0, PA_WARN), F_HIDDEN, !sas);
  i = findWidget(0, PA_SAS);
  setFlag(0, i, F_HIDDEN, !sas);
  if (sas) {
    char g[12];
    const char* d = r.sas;
    int n = (int)strlen(d);
    if (n > 6) n = 6;
    int k = 0;
    for (int c = 0; c < n; c++) { if (c == 3) g[k++] = ' '; g[k++] = d[c]; }
    g[k] = 0;
    setDyn(0, i, g, FONT_D40, 10);
  }
  // buttons
  setFlag(0, findWidget(0, PA_OPEN), F_HIDDEN, !(idle && !r.paired));
  setFlag(0, findWidget(0, PA_UNPAIR), F_HIDDEN, !(idle && r.paired));
  setFlag(0, findWidget(0, PA_CANCEL), F_HIDDEN, !waiting);
  setFlag(0, findWidget(0, PA_MATCH), F_HIDDEN, !sas);
  setFlag(0, findWidget(0, PA_NOMATCH), F_HIDDEN, !sas);
  i = findWidget(0, PA_OPEN);
  setStr(0, i, (r.last == PairEvent::Failed || r.last == PairEvent::Timeout || r.last == PairEvent::Rejected) ? S_PA_RETRY : S_PA_OPEN);
}

void Ui::actPair(int id) {
  switch (id) {
    case ID_BACK: {
      const RemoteStatus& r = be_.remote();
      if (r.window_open || r.sas_ready) be_.pairCancel();
      goBack();
      break;
    }
    case PA_OPEN: if (!be_.pairOpen()) toastStr(S_T_PAIR_FAIL); break;
    case PA_UNPAIR: openConfirm(CA_UNPAIR, S_CF_UNPAIR_TITLE, nullptr, S_CF_UNPAIR_MSG, S_PA_UNPAIR, S_CANCEL); break;
    case PA_CANCEL: be_.pairCancel(); break;
    case PA_MATCH: be_.pairConfirm(true); break;
    case PA_NOMATCH: be_.pairConfirm(false); break;
    default: break;
  }
}

// ---------------------------------------------------------------- TOUCH CALIBRATION (Main118 adaptive)
// The same screen, affine model (fitAffine), 6.0 px fit bound, PCTC record and transactional Save. When the five existing targets do not
// give an applicable, independently validated map, further spread targets are shown and slots that disagree are set aside and measured
// again -- user-paced, with no attempt or session cap. Every press is reduced to ONE aggregate (count, raw sums, raw min/max): no sample
// buffer, O(12) work per press. Validation presses are mapped through the candidate, scored and discarded; they never enter a fit.
// Implementation constants (HOST-justified, tests/test_touchcal118.cpp D4): a press needs >= kTcMinSamples contact samples whose raw
// spread is <= kTcSpread counts per axis (9 px x / 7 px y on the harness panel model); every kept slot is judged by its leave-one-out
// (deleted) residual: above kTcOutlierPx it is set aside once 6+ slots exist, and the fit is applicable only with RMS <= kTcFitPx (the
// existing 6.0 px bound) and every deleted residual <= kTcLooPx; validation needs RMS <= kTcFitPx and every point <= kTcOutlierPx.
// No threshold is loosened within a session.
static const int16_t kTcFitPts[12][2] = {{28, 56}, {292, 56}, {28, 160}, {292, 160}, {160, 108},                 // existing five
                                         {160, 214}, {28, 108}, {292, 108}, {28, 214}, {292, 214}, {94, 82}, {226, 134}};   // extra
static const int16_t kTcValPts[3][2] = {{94, 134}, {226, 82}, {160, 186}};                                           // held out
static const int kTcBox = 33;
static const uint16_t kTcMinSamples = 5, kTcSpread = 90;
static const float kTcFitPx = 6.0f, kTcOutlierPx = 12.0f, kTcLooPx = 8.0f;

void Ui::tcReset() {
  for (int k = 0; k < 12; k++) tc_fit_[k] = TcSlot{0, 0, 0, 0};
  tc_vn_ = 0; tc_phase_ = 0; tc_target_ = 0; tc_rejects_ = 0; tc_pause_why_ = 0; tc_last_reject_ = false; tc_fit_ok_ = false;
  tc_last_remeasure_ = -1; tc_fit_epoch_ = 0; tc_val_epoch_ = 0xFFFFFFFFu; tc_excluded_ = tc_unstable_ = tc_val_fails_ = 0;
  tc_sx_ = tc_sy_ = 0; tc_cnt_ = 0; tc_rms_ = 0; tc_val_rms_ = tc_val_max_ = 0; tc_ok_ = false;
  tc_tap_armed_ = tc_tap_down_ = false; tc_tap_n_ = 0;
}
void Ui::tcTargetXY(int* x, int* y) const {
  if (tc_target_ >= 100) { *x = kTcValPts[tc_target_ - 100][0]; *y = kTcValPts[tc_target_ - 100][1]; }
  else { *x = kTcFitPts[tc_target_ < 0 ? 0 : tc_target_][0]; *y = kTcFitPts[tc_target_ < 0 ? 0 : tc_target_][1]; }
}
int Ui::tcKeptCount() const { int n = 0; for (int k = 0; k < 12; k++) n += tc_fit_[k].state == 1; return n; }

void Ui::buildTouchCal() {
  addHeader(S_TC_TITLE, true);
  int i;
  if (tc_stage_ == 0) {
    i=addW(0,K_LABEL,TC_INTRO,26,58,282,30,ST_LABEL,F_LEFT);setStr(0,i,S_TC_MODE);
    i=addW(0,K_LABEL,TC_NOTE,26,96,282,50,ST_LABEL,F_LEFT|F_WRAP);setStr(0,i,S_TC_INSTRUCTION);
    i=addW(0,K_LABEL,TC_NOHOOK,26,152,282,36,ST_LABEL2,F_LEFT|F_WRAP);setStr(0,i,S_TC_SUPPORT);
    i=addW(0,K_BUTTON,TC_START,8,kFooterY,kStopX-16,kBtnH,ST_PRIMARY,0);setStr(0,i,S_START);
  } else if(tc_stage_==-1 || tc_stage_==7){
    if(tc_stage_==-1){
      i=addW(0,K_LABEL,TC_INTRO,12,44,296,32,ST_LABEL,F_LEFT);setStr(0,i,S_TR_HEAD);
      i=addW(0,K_LABEL,TC_STEP,12,82,296,24,ST_WARN,F_LEFT);setStr(0,i,S_TR_PRESS_WARN);
      i=addW(0,K_LABEL,TC_RESULT,12,112,296,40,ST_LABEL2,F_LEFT|F_WRAP);setStr(0,i,S_TR_CHECK_BODY);
      i=addW(0,K_LABEL,TC_NOTE,12,160,296,24,ST_LABEL,F_LEFT);setStr(0,i,S_TR_PRESERVE);
      i=addW(0,K_BUTTON,TC_START,8,kFooterY,kStopX-16,kBtnH,ST_BTN,F_DISABLED);setStr(0,i,S_TR_CHECKING);
    }else{
      i=addW(0,K_LABEL,TC_INTRO,12,40,296,104,ST_WARN,F_LEFT|F_WRAP);setStr(0,i,S_TR_FAIL);
      i=addW(0,K_LABEL,TC_NOTE,12,148,296,44,ST_LABEL2,F_LEFT|F_WRAP);setStr(0,i,S_TR_KEEP);
    }
  } else if (tc_stage_ == 1) {
    // strip: step (between the two top corner targets) and the cancel hint (left of the top-right target); caption away from the target
    i = addW(0, K_LABEL, TC_STEP, 52, 36, 118, 18, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_14, 24);
    i = addW(0, K_LABEL, TC_NOTE, 176, 36, 94, 18, ST_LABEL2, F_RIGHT); setStr(0, i, S_TR_HOLD_CANCEL);
    int tx, ty; tcTargetXY(&tx, &ty);
    i = addW(0, K_LABEL, TC_RESULT, 24, ty <= 120 ? 146 : 58, 272, 40, ST_LABEL, F_WRAP); setDyn(0, i, "", FONT_14, 96);
    i = addW(0, K_CROSS, TC_CROSS, tx - kTcBox / 2, ty - kTcBox / 2, kTcBox, kTcBox, ST_LABEL, 0);
  } else if (tc_stage_ == 8) {
    i = addW(0, K_LABEL, TC_RESULT, 12, 42, 296, 28, ST_WARN, F_LEFT); setStr(0, i, S_TC_PAUSED);
    i = addW(0, K_LABEL, TC_NOTE, 12, 76, 296, 22, ST_LABEL, F_LEFT); setStr(0, i, tc_pause_why_ == 2 ? S_TC_PAUSE_UNSTABLE : S_TC_PAUSE_TIMEOUT);
    i = addW(0, K_LABEL, TC_STEP, 12, 102, 296, 22, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_14, 64);
    i = addW(0, K_LABEL, TC_INTRO, 12, 140, 296, 48, ST_LABEL, F_LEFT | F_WRAP); setStr(0, i, S_TC_PAUSE_HINT);
  } else {
    i = addW(0, K_LABEL, TC_RESULT, 8, 40, 304, 30, ST_HOME_OK, 0); setStr(0, i, S_TC_DONE); W(0, i).font = FONT_20B;
    i = addW(0, K_LABEL, TC_NOTE, 8, 76, 304, 22, ST_LABEL, 0); setDyn(0, i, "", FONT_16B, 64);
    i = addW(0, K_LABEL, TC_STEP, 8, 102, 304, 20, ST_LABEL2, 0); setDyn(0, i, "", FONT_12, 64);
    i = addW(0, K_LABEL, TC_INTRO, 8, 132, 304, 22, ST_LABEL, 0); setStr(0, i, S_TC_SAVE_HINT);
    i = addW(0, K_LABEL, TC_NOHOOK, 8, 156, 304, 36, ST_WARN, F_LEFT | F_WRAP | F_HIDDEN); setStr(0, i, S_TC_NOHOOK);
    i = addW(0, K_BUTTON, TC_SAVE, 8, kFooterY, 88, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_TC_SAVE);
    i = addW(0, K_BUTTON, TC_AGAIN, 104, kFooterY, 88, kBtnH, ST_BTN, 0); setStr(0, i, S_TC_AGAIN);
  }
}

void Ui::updateTouchCal(const Snapshot&) {
  char b[96], v[16], w[16];
  if (tc_stage_ == 1) {
    if (tc_phase_ == 1) ufmt(b, sizeof(b), kStrText[S_TC_VAL_FMT], (int)tc_vn_ + 1);
    else if (tc_target_ < 5 && tcKeptCount() < 5 && tc_fit_[tc_target_].state == 0) ufmt(b, sizeof(b), kStrText[S_TC_STEP_FMT], (int)tc_target_ + 1);
    else ufmt(b, sizeof(b), "%s", kStrText[S_TC_EXTRA]);
    setDyn(0, findWidget(0, TC_STEP), b, FONT_14, 24);
    const int r = findWidget(0, TC_RESULT);
    if (tc_last_reject_) { setDyn(0, r, kStrText[S_TC_REJECT], FONT_14, 96); W(0, r).style = ST_WARN; }
    else if (tc_phase_ == 1) { setDyn(0, r, kStrText[S_TC_VALIDATING], FONT_14, 96); W(0, r).style = ST_LABEL; }
    else if (tcKeptCount() >= 5 || tc_target_ >= 5) {
      if (tcKeptCount() >= 3) { fmtFixed(v, sizeof(v), tc_rms_, 1); ufmt(b, sizeof(b), kStrText[S_TC_IMPROVING_FMT], v); } else ufmt(b, sizeof(b), "%s", kStrText[S_TC_IMPROVING]);
      setDyn(0, r, b, FONT_14, 96); W(0, r).style = ST_LABEL;
    } else { setDyn(0, r, kStrText[S_TC_PRESS], FONT_14, 96); W(0, r).style = ST_LABEL; }
  } else if (tc_stage_ == 8) {
    ufmt(b, sizeof(b), kStrText[S_TC_KEPT_FMT], tcKeptCount());
    setDyn(0, findWidget(0, TC_STEP), b, FONT_14, 64);
  } else if (tc_stage_ == 6) {
    fmtFixed(v, sizeof(v), tc_rms_, 1); fmtFixed(w, sizeof(w), tc_val_rms_, 1);
    ufmt(b, sizeof(b), kStrText[S_TC_DONE_FMT], v, w);
    setDyn(0, findWidget(0, TC_NOTE), b, FONT_16B, 64);
    ufmt(b, sizeof(b), kStrText[S_TC_COUNTS_FMT], tcKeptCount(), (int)tc_excluded_, (int)tc_unstable_);
    setDyn(0, findWidget(0, TC_STEP), b, FONT_12, 64);
    setFlag(0, findWidget(0, TC_NOHOOK), F_HIDDEN, hooks_ != nullptr);
    setFlag(0, findWidget(0, TC_SAVE), F_DISABLED, !tc_ok_ || hooks_ == nullptr);
  }
}

void Ui::tcCollect(const TouchEvent& e, bool final_point) {
  if (tc_stage_ != 1) return;
  if (e.type == TouchEvent::Down) { tc_sx_ = tc_sy_ = 0; tc_cnt_ = 0; tc_minx_ = tc_miny_ = 0xFFFF; tc_maxx_ = tc_maxy_ = 0; }
  // Average only samples that are an actual contact at the press admission strength. During the release debounce the press is
  // still "held" but the samples are the idle/lifting reading; averaging them would pull every target toward the same idle raw,
  // an affine-consistent contraction the rms check cannot see, and runtime touches would land tens of pixels off.
  const bool contact = rawContact(e.raw) && rawStrength(e.raw) >= (int)raw_recovery_.threshold() + 80;
  if ((e.type == TouchEvent::Down || e.type == TouchEvent::Move) && contact && tc_cnt_ < 60000) {
    tc_sx_ += e.raw_x; tc_sy_ += e.raw_y; tc_cnt_++;
    if (e.raw_x < tc_minx_) tc_minx_ = e.raw_x; if (e.raw_x > tc_maxx_) tc_maxx_ = e.raw_x;
    if (e.raw_y < tc_miny_) tc_miny_ = e.raw_y; if (e.raw_y > tc_maxy_) tc_maxy_ = e.raw_y;
  }
  if (final_point) tcPress();
}

// One released press on the shown target: accept it as that slot's aggregate, or reject it (same target again; three in a row pause).
void Ui::tcPress() {
  point_since_ = now_;
  const bool stable = tc_cnt_ >= kTcMinSamples && tc_maxx_ - tc_minx_ <= kTcSpread && tc_maxy_ - tc_miny_ <= kTcSpread;
  if (!stable) {
    tc_unstable_++; tc_last_reject_ = true;
    if (++tc_rejects_ >= 3) { tcPause(2); return; }
    force_ = true;
    return;
  }
  tc_rejects_ = 0; tc_last_reject_ = false;
  const float mx = (float)tc_sx_ / (float)tc_cnt_, my = (float)tc_sy_ / (float)tc_cnt_;
  tc_cnt_ = 0;
  if (tc_target_ >= 100) {
    const int k = tc_target_ - 100;
    tc_vx_[k] = mx; tc_vy_[k] = my;
    if (++tc_vn_ >= 3) { tcScoreValidation(); if (tc_stage_ != 1) return; }
  } else if (tc_target_ >= 0 && tc_target_ < 12) {
    TcSlot& sl = tc_fit_[tc_target_];
    sl.rx = mx; sl.ry = my; sl.state = 1; sl.presses = (uint8_t)(sl.presses < 255 ? sl.presses + 1 : 255);   // a re-measure replaces the old aggregate
    tc_fit_epoch_++;
    tcRefit();
  }
  const int8_t old = tc_target_;
  tcNextTarget();
  if (tc_stage_ == 1) {
    if (tc_target_ != old || tc_phase_ == 1) rebuildScreen(); else force_ = true;
  }
}

// Leverage h_j of each kept slot for the affine design [rx ry 1] (identical for both screen axes): h = 1/n + d' S^-1 d with d the
// centred raw point and S its scatter matrix. A slot's leave-one-out (deleted) residual e/(1-h) is the error the map WITHOUT that
// slot predicts there. With the five base targets the corners have h = 0.7, so a fit absorbs ~70 % of one corner's press error and
// its plain residual hides it (HOST D4: a 12 px corner error left a validated map 14 px off near that corner).
static bool tcLeverage(const float* rx, const float* ry, int n, float* h) {
  double mx = 0, my = 0;
  for (int j = 0; j < n; j++) { mx += rx[j]; my += ry[j]; }
  mx /= n; my /= n;
  double sxx = 0, sxy = 0, syy = 0;
  for (int j = 0; j < n; j++) { const double dx = rx[j] - mx, dy = ry[j] - my; sxx += dx * dx; sxy += dx * dy; syy += dy * dy; }
  const double det = sxx * syy - sxy * sxy;
  if (!(det > 1e-9 * sxx * syy) || !(sxx > 0) || !(syy > 0)) return false;
  for (int j = 0; j < n; j++) { const double dx = rx[j] - mx, dy = ry[j] - my; h[j] = (float)(1.0 / n + (dx * dx * syy - 2 * dx * dy * sxy + dy * dy * sxx) / det); }
  return true;
}

// Least-squares affine on the kept slots. Every slot is judged by its deleted residual: once 6+ slots exist the worst one above
// kTcOutlierPx is set aside (re-measured later); the fit is applicable only when the plain RMS is <= kTcFitPx AND no deleted residual
// exceeds kTcLooPx (each kept press agrees within 8 px with the map the others make), then the held-out validation decides.
void Ui::tcRefit() {
  float rx[12], ry[12], sx[12], sy[12], h[12]; int8_t idx[12]; int n = 0; float dmax = 0;
  for (int pass = 0; pass < 2; pass++) {
    n = 0;
    for (int k = 0; k < 12; k++) if (tc_fit_[k].state == 1) { rx[n] = tc_fit_[k].rx; ry[n] = tc_fit_[k].ry; sx[n] = kTcFitPts[k][0]; sy[n] = kTcFitPts[k][1]; idx[n] = (int8_t)k; n++; }
    float rms = 0; const bool ok = n >= 3 && fitAffine(rx, ry, sx, sy, n, tc_m_, &rms);
    tc_rms_ = ok ? rms : 99.9f;
    if (!ok) { tc_fit_ok_ = false; return; }
    const bool lev = n >= 4 && tcLeverage(rx, ry, n, h);
    int worst = -1; dmax = 0;
    for (int j = 0; j < n; j++) {
      float x, y; applyAffine(tc_m_, rx[j], ry[j], &x, &y);
      const float e = hypotf(x - sx[j], y - sy[j]);
      const float d = lev ? e / fmaxf(1.0f - h[j], 0.05f) : 1e6f;
      if (d > dmax || worst < 0) { dmax = d; worst = j; }
    }
    if (pass == 0 && n >= 6 && dmax > kTcOutlierPx && worst >= 0) { tc_fit_[idx[worst]].state = 2; tc_excluded_++; continue; }
    break;
  }
  // coverage: one kept slot in each quadrant and one central
  bool ul = false, ur = false, ll = false, lr = false, c = false;
  for (int k = 0; k < 12; k++) {
    if (tc_fit_[k].state != 1) continue;
    const int x = kTcFitPts[k][0], y = kTcFitPts[k][1];
    if (x < 150 && y < 110) ul = true; if (x > 170 && y < 110) ur = true; if (x < 150 && y > 130) ll = true; if (x > 170 && y > 130) lr = true;
    if (x >= 120 && x <= 200 && y >= 80 && y <= 160) c = true;
  }
  tc_fit_ok_ = n >= 5 && tc_rms_ <= kTcFitPx && dmax <= kTcLooPx && validTouchMap(tc_m_) && ul && ur && ll && lr && c;
}

// Next target: unfinished existing five -> validation (applicable fit that changed since the last failed round) -> unused extra target ->
// a slot set aside -> the kept slot with the largest residual (never the same slot twice in a row when another exists).
void Ui::tcNextTarget() {
  if (tc_phase_ == 1) { if (tc_vn_ < 3) { tc_target_ = (int8_t)(100 + tc_vn_); return; } tc_phase_ = 0; }
  for (int k = 0; k < 5; k++) if (tc_fit_[k].state == 0) { tc_target_ = (int8_t)k; return; }
  if (tc_fit_ok_ && tc_fit_epoch_ != tc_val_epoch_) { tc_phase_ = 1; tc_vn_ = 0; tc_target_ = 100; return; }
  for (int k = 5; k < 12; k++) if (tc_fit_[k].state == 0) { tc_target_ = (int8_t)k; return; }
  for (int k = 0; k < 12; k++) if (tc_fit_[k].state == 2 && k != tc_last_remeasure_) { tc_target_ = (int8_t)k; tc_last_remeasure_ = (int8_t)k; return; }
  int worst = -1; float we = -1;
  for (int k = 0; k < 12; k++) {
    if (tc_fit_[k].state == 0 || k == tc_last_remeasure_) continue;
    float e = 1e6f;
    if (tc_fit_[k].state == 1 && tcKeptCount() >= 3) { float x, y; applyAffine(tc_m_, tc_fit_[k].rx, tc_fit_[k].ry, &x, &y); e = hypotf(x - kTcFitPts[k][0], y - kTcFitPts[k][1]); }
    if (e > we) { we = e; worst = k; }
  }
  if (worst < 0) worst = tc_last_remeasure_ >= 0 ? tc_last_remeasure_ : 0;
  tc_target_ = (int8_t)worst; tc_last_remeasure_ = (int8_t)worst;
}

void Ui::tcScoreValidation() {
  float ss = 0, mx = 0;
  for (int k = 0; k < 3; k++) {
    float x, y; applyAffine(tc_m_, tc_vx_[k], tc_vy_[k], &x, &y);
    const float e = (isfinite(x) && isfinite(y)) ? hypotf(x - kTcValPts[k][0], y - kTcValPts[k][1]) : 1e6f;
    ss += e * e; if (e > mx) mx = e;
  }
  tc_val_rms_ = sqrtf(ss / 3); tc_val_max_ = mx; tc_vn_ = 0;   // the round's presses are discarded either way
  if (tc_fit_ok_ && tc_val_rms_ <= kTcFitPx && tc_val_max_ <= kTcOutlierPx) { tc_ok_ = true; tc_stage_ = 6; tc_phase_ = 0; rebuildScreen(); return; }
  tc_val_fails_++; tc_val_epoch_ = tc_fit_epoch_; tc_phase_ = 0;   // a fresh round only after the fit changes again
}

void Ui::tcPause(uint8_t why) {
  tc_pause_why_ = why; tc_stage_ = 8; tc_rejects_ = 0; tc_last_reject_ = false; tc_cnt_ = 0;
  rebuildScreen();
}

void Ui::actTouchCal(int id) {
  switch (id) {
    case ID_BACK: raw_recovery_.cancel();if(recovery_owned_)be_.touchRecoveryExit();recovery_owned_=false;tc_stage_ = 0; goBack(); break;
    case TC_START: enterTouchRecovery(); break;
    case TC_AGAIN: if(recovery_owned_)be_.touchRecoveryExit();recovery_owned_=false;enterTouchRecovery(tc_boot_);break;
    case TC_SAVE:
      if (hooks_ && tc_ok_ && recovery_owned_ && recovery_epoch_==be_.inputEpoch()) {
        if(hooks_->saveTouchRecordAt(tc_m_,raw_recovery_.threshold(),recovery_epoch_)){toastStr(S_T_SAVED);tc_stage_=0;be_.touchRecoveryExit();recovery_owned_=false;goBack();}else toastStr(S_SET_IO);
      }
      else toastStr(S_T_NO_HOOK);
      break;
    default: break;
  }
}

// ---------------------------------------------------------------- INFO
void Ui::buildInfo() {
  addHeader(S_IN_TITLE, true);
  static const int ls[6] = {S_IN_FW, S_IN_BOARD, S_IN_PANEL, S_IN_OUTPUT, S_IN_UPTIME, S_IN_HEAP};
  for (int k = 0; k < 6; k++) {
    int i = addW(0, K_LABEL, (uint8_t)(IN_L0 + k), 12, 34 + k * 24, 84, 23, ST_LABEL2, F_LEFT); setStr(0, i, ls[k]);
    i = addW(0, K_LABEL, (uint8_t)(IN_V0 + k), 96, 34 + k * 24, 212, 23, ST_LABEL, F_RIGHT); setDyn(0, i, "", FONT_14, 40);
    i=addW(0,K_FILL,(uint8_t)(200+k),12,57+k*24,296,1,ST_RULE,0);
  }
  int i = addW(0, K_LABEL, IN_BANNER, 8, 178, 304, 14, ST_WARN, F_LEFT | F_HIDDEN); setStr(0, i, S_IN_DEFAULTS);
  i = addW(0, K_BUTTON, IN_RESET, 8, kFooterY, kStopX - 16, kBtnH, ST_OUTLINE, F_FX); setStr(0, i, S_IN_RESET);
}

void Ui::updateInfo(const Snapshot&) {
  const InfoStatus& n = be_.info();
  char b[48];
  fitInto(b, sizeof(b), n.fw_version && n.fw_version[0] ? n.fw_version : kStrText[S_IN_UNKNOWN], FONT_14, 212); setDyn(0, findWidget(0, IN_V0), b, FONT_14, 40);
  fitInto(b, sizeof(b), n.board && n.board[0] ? n.board : kStrText[S_IN_UNKNOWN], FONT_14, 212); setDyn(0, findWidget(0, IN_V1), b, FONT_14, 40);
  fitInto(b, sizeof(b), n.panel && n.panel[0] ? n.panel : kStrText[S_IN_UNKNOWN], FONT_14, 212); setDyn(0, findWidget(0, IN_V2), b, FONT_14, 40);
  setDyn(0, findWidget(0, IN_V3), kStrText[n.output_enabled ? S_IN_OUT_ON : S_IN_OUT_OFF], FONT_14, 40);
  ufmt(b, sizeof(b), kStrText[S_IN_UPTIME_FMT], (int)(n.uptime_s / 3600), (int)((n.uptime_s / 60) % 60), (int)(n.uptime_s % 60));
  setDyn(0, findWidget(0, IN_V4), b, FONT_14, 40);
  if(n.free_heap)ufmt(b, sizeof(b), kStrText[S_IN_HEAP_FMT], (int)(n.free_heap / 1024));else ufmt(b,sizeof(b),"—");
  setDyn(0, findWidget(0, IN_V5), b, FONT_14, 40);
  setFlag(0, findWidget(0, IN_BANNER), F_HIDDEN, !n.settings_default_used);
  setLock(0, findWidget(0, IN_RESET), running());
}

void Ui::actInfo(int id) {
  switch (id) {
    case ID_BACK: goBack(); break;
    case IN_RESET: openConfirm(CA_RESET_SETTINGS, S_CF_RESET_TITLE, nullptr, S_CF_RESET_MSG, S_CF_RESET, S_CANCEL); break;
    default: break;
  }
}

// ---------------------------------------------------------------- HELP
static const int kHelpT[8]={S_HP_P1_T,S_HP_P2_T,S_HP_P3_T,S_HP_P4_T,S_HP_P5_T,S_HP_P6_T,S_HP_P7_T,S_HP_P8_T};
static const int kHelpI[8]={S_HP_I1,S_HP_I2,S_HP_I3,S_HP_I4,S_HP_I5,S_HP_I6,S_HP_I7,S_HP_I8};
static const int kHelpB[8][2]={{S_HP_P1_B,S_HP_P1_C},{S_HP_P2_B,S_HP_P2_C},{S_HP_P3_B,S_HP_P3_C},{S_HP_P4_B,S_HP_P4_C},{S_HP_P5_B,S_HP_P5_C},{S_HP_P6_B,S_HP_P6_C},{S_HP_P7_B,S_HP_P7_C},{S_HP_P8_B,S_HP_P8_C}};
void Ui::buildHelp(){
 addHeader(S_HP_TITLE,true,172);
 int i=addW(0,K_LABEL,HP_PAGE,252,4,60,24,ST_LABEL2,0);setDyn(0,i,"",FONT_14,12);
 if(help_topic_<0){
  for(int k=0;k<4;++k){i=addW(0,K_ROW,(uint8_t)(40+k),12,36+36*k,296,36,ST_FLAT_ROW,F_LEFT);setStr(0,i,kHelpI[page_*4+k]);}
 }else{
  i=addW(0,K_LABEL,HP_PTITLE,8,34,304,24,ST_LABEL,F_LEFT);setStr(0,i,kHelpT[help_topic_]);
  i=addW(0,K_LABEL,HP_BODY,8,60,304,132,ST_LABEL2,F_LEFT|F_WRAP);setStr(0,i,kHelpB[help_topic_][help_detail_]);
 }
 i=addW(0,K_BUTTON,HP_PREV,8,kFooterY,88,kBtnH,ST_PRIMARY,0);setStr(0,i,S_PREV);
 i=addW(0,K_BUTTON,HP_NEXT,104,kFooterY,88,kBtnH,ST_PRIMARY,0);setStr(0,i,S_NEXT);
}
void Ui::updateHelp(const Snapshot&){
 char b[16];int page=help_topic_<0?page_:help_detail_;ufmt(b,sizeof(b),"%d / 2",page+1);
 setDyn(0,findWidget(0,HP_PAGE),b,FONT_14,12);
 setFlag(0,findWidget(0,HP_PREV),F_DISABLED,page==0);setFlag(0,findWidget(0,HP_NEXT),F_DISABLED,page==1);
}
void Ui::actHelp(int id){
 if(id==ID_BACK){if(help_topic_>=0){help_topic_=-1;help_detail_=0;rebuildScreen();}else goBack();return;}
 if(help_topic_<0&&id>=40&&id<44){help_topic_=page_*4+id-40;help_detail_=0;rebuildScreen();return;}
 if(id==HP_PREV||id==HP_NEXT){int& page=help_topic_<0?page_:help_detail_;page=id==HP_NEXT?1:0;rebuildScreen();}
}

}  // namespace pc
