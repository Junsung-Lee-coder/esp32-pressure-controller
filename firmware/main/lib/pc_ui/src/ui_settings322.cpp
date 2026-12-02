// ui_settings322.cpp -- R322 settings hubs, the functional menus M1..M8
// (every public Settings field from ui_catalog322.h, edited on parameter_draft_ and saved only by the menu's Save),
// the read-only 진단 / 모델 상태 pages, the current-reference work screen, and the 연결 screens (Wi-Fi(OTA) one-shot update
// check, Wi-Fi credentials through the secret keyboard, ESP-NOW 리모컨) which talk ONLY to UiBackend::connView/connRequest.
//  * No screen in this file draws or honours STOP except SC_CURZERO (isStopScreen() in pc_ui.h is the single source).
//  * Entering any of these screens never stops or cancels anything; requests that need Stopped are refused with guidance.
//  * Cross-field conditions (same sensor address, detect >= trip) are warnings; the store validates ranges on Save.
#include "pc_ui.h"
#include "pc_pair_accept.h"
#include "ui_util.h"
#include "ui_ids.h"
#include "ui_parameters.h"
#include "ui_numfmt.h"
#include "ui_catalog322.h"
#include "pc_pid.h"
#include "pc_slot.h"
#include <string.h>
#include <stdio.h>

namespace pc {
using namespace ui;

// ================================================================ hubs (dense display slots, stable widget IDs)
static Rect hubRect(int slot) { return rcMake(slot % 2 ? 168 : 12, 34 + (slot / 2) * 32, 140, 32); }

void Ui::buildSettings() {
  addHeader(S_SET_TITLE, true, 200);
  // Connection and Advanced form the last row; catalog indices still map to the original action IDs.
  static const uint8_t order[] = {0, 1, 2, 3, 4, 5, 7, 8, 6, 9};
  int slot = 0;
  for (int k : order) {
    if (!kHubBasic[k].label) continue;
    const Rect r = hubRect(slot++);
    const int i = addW(0, K_ROW, (uint8_t)(SH_CELL0 + k), r.x, r.y, r.w, r.h, ST_FLAT_ROW, F_LEFT);
    setPtr(0, i, kHubBasic[k].label, FONT_14);
  }
  // passive note while a run continues (settings never stop it); left of the STOP quiet zone, never interactive
  const int n = addW(0, K_LABEL, SH_RUNCHIP, 8, 198, kStopX - 16, 34, ST_WARN, F_LEFT | F_WRAP | F_HIDDEN);
  setStr(0, n, S_SH_RUNNOTE);
}

void Ui::updateSettings(const Snapshot& s) {
  (void)s;
  const bool run = running();
  setFlag(0, findWidget(0, SH_RUNCHIP), F_HIDDEN, !run);
  for (int k = 0; k < 10; k++) if (kHubBasic[k].label) setLock(0, findWidget(0, SH_CELL0 + k), run && kHubBasic[k].needs_stop);
}

void Ui::hubOpen(int8_t menu, uint8_t screen, bool needs_stop) {
  if (menu >= 0) { menu_ = (uint8_t)menu; menu_ret_page_ = 0; gotoScreen(SC_SETMENU, true); return; }
  if (needs_stop && running()) { toastStr(S_LOCK_TOAST); return; }
  gotoScreen(screen, true);
}

void Ui::actSettings(int id) {
  if (id == ID_BACK) { goBack(); return; }
  if (id >= SH_CELL0 && id <= SH_CELL9) { const HubCell& c = kHubBasic[id - SH_CELL0]; if (c.label) hubOpen(c.menu, c.screen, c.needs_stop); }
}

void Ui::buildSetAdv() {
  addHeader(S_SA_TITLE, true, 200);
  int slot = 0;
  for (int k = 0; k < 8; k++) {
    if (!kHubAdvanced[k].label) continue;
    const Rect r = hubRect(slot++);
    const int i = addW(0, K_ROW, (uint8_t)(SA_CELL0 + k), r.x, r.y, r.w, r.h, ST_FLAT_ROW, F_LEFT);
    setPtr(0, i, kHubAdvanced[k].label, FONT_14);
  }
  // Same reset confirmation and run lock, immediately after diagnostics.
  const Rect reset = hubRect(slot);
  const int i = addW(0, K_ROW, SA_RESET, reset.x, reset.y, reset.w, reset.h, ST_FLAT_ROW, F_LEFT);
  setStr(0, i, S_IN_RESET);
  const int n = addW(0, K_LABEL, SA_RUNCHIP, 8, 198, kStopX - 16, 34, ST_WARN, F_LEFT | F_WRAP | F_HIDDEN);
  setStr(0, n, S_SH_RUNNOTE);
}

void Ui::updateSetAdv(const Snapshot& s) {
  (void)s;
  setFlag(0, findWidget(0, SA_RUNCHIP), F_HIDDEN, !running());
  setLock(0, findWidget(0, SA_RESET), running());   // Main122: as 기기 정보 IN_RESET
}

void Ui::actSetAdv(int id) {
  if (id == ID_BACK) { goBack(); return; }
  if (id >= SA_CELL0 && id <= SA_CELL7) { const HubCell& c = kHubAdvanced[id - SA_CELL0]; if(c.label)hubOpen(c.menu, c.screen, c.needs_stop); }
  // Main122: the same confirmation as 기기 정보 (ui_screens_c.cpp actInfo IN_RESET); confirm re-checks running() (ui_modals.cpp actConfirm)
  if (id == SA_RESET) openConfirm(CA_RESET_SETTINGS, S_CF_RESET_TITLE, nullptr, S_CF_RESET_MSG, S_CF_RESET, S_CANCEL);
}

// ================================================================ functional menus (SC_SETMENU)
int Ui::menuRowCount() const {
  int n = 0;
  for (int r = 0; r < kCat322Count; r++) if (catInMenuList(kCat322[r], menu_)) n++;
  return n;
}

int Ui::menuRowAt(int ordinal) const {
  if (ordinal < 0) return -1;
  for (int r = 0; r < kCat322Count; r++)
    if (catInMenuList(kCat322[r], menu_) && ordinal-- == 0) return r;
  return -1;
}

static int menuEditCode(const CatRow& c) {   // form field code of an editable row (formSpec FK_SET), -1 none
  if (c.act == CA2_GP) return c.field;
  return -1;
}

void Ui::menuEnterDraft() {
  parameter_draft_ = be_.settings();
  parameter_generation_ = parameter_draft_.generation;
  parameter_changed_ = false;
}

bool Ui::menuDraftStale() const { return be_.settings().generation != parameter_generation_; }

void Ui::menuRowValue(int row, char* out, int cap, FontId* f) const {
  const CatRow& c = kCat322[row];
  const Settings& d = parameter_draft_;
  *f = FONT_16B;
  out[0] = 0;
  switch (c.act) {
    case CA2_GP: formValue(menuEditCode(c), out, cap); return;
    case CA2_ZERO: ufmt(out, (size_t)cap, "%s", kStrText[d.zero_valid ? S_SM_V_DONE : S_SM_V_NOTYET]); *f = FONT_14; return;
    case CA2_CURZERO: ufmt(out, (size_t)cap, "%s", kStrText[d.cur_zero_acquired ? S_SM_V_DONE : S_SM_V_NOTYET]); *f = FONT_14; return;
    case CA2_NOMINAL: ufmt(out, (size_t)cap, "%s", kStrText[d.ack_current_nominal ? S_SM_V_ALLOW : S_SM_V_DENY]); *f = FONT_14; return;
    case CA2_SPDRESET: ufmt(out, (size_t)cap, "%s", kStrText[d.spd.valid ? S_SM_V_RESET : S_SM_V_NOTUNE]); *f = FONT_14; return;
    case CA2_LINK: ufmt(out, (size_t)cap, "%s", kStrText[S_SM_V_OPEN]); *f = FONT_14; return;
    default: return;
  }
}

void Ui::menuWarn(char* out, int cap) const {
  const Settings& d = parameter_draft_;
  out[0] = 0;
  // Main118 tiers: addresses on 압력·센서 (2); detect >= trip on 전류 보호 (1, trip) and 전류 역방향 (8); partial model on 모델·응답 (7)
  if (menu_ == 2 && d.atm_addr != 0 && d.atm_addr == d.pipe_addr) ufmt(out, (size_t)cap, "%s", kStrText[S_SM_W_ADDR]);

}

void Ui::buildSetMenu() {
  addHeader(S_SET_TITLE, true, 200);
  setPtr(0, findWidget(0, ID_TITLE), kMenuTitle322[menu_ < kMenuCells ? menu_ : 0], FONT_16B);
  for (int j = 0; j < kMenuRowsPerPage; j++) {
    const int row = addW(0, K_ROW, (uint8_t)(FM_TILE0 + j), 12, 34 + j * 40, 296, 38, ST_FLAT_ROW, 0);
    setDyn(0, row, "", FONT_14, 40);
    setDyn2(0, row, "", FONT_16B, 40);
    menu_shown_[j] = -1;
  }
  int i = addW(0, K_LABEL, SM_WARN, 12, 156, 296, 16, ST_WARN, F_LEFT); setDyn(0, i, "", FONT_12, 80);
  i = addW(0, K_LABEL, FM_BANNER, 12, 174, 296, 18, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 80);
  // footer strictly left of the STOP quiet zone (x < kStopX): prev / page / next / save
  i = addW(0, K_BUTTON, FM_PREV, 8, kFooterY, 44, kBtnH, ST_BTN, 0); setStr(0, i, S_PREV);
  i = addW(0, K_LABEL, FM_PAGE, 52, kFooterY, 40, kBtnH, ST_LABEL2, 0); setDyn(0, i, "", FONT_14, 12);
  i = addW(0, K_BUTTON, FM_NEXT, 92, kFooterY, 44, kBtnH, ST_BTN, 0); setStr(0, i, S_NEXT);
  i = addW(0, K_BUTTON, FM_SAVE, 140, kFooterY, kStopX - 148, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_SAVE);
  page_ = menu_ret_page_;
  menu_ret_page_ = 0;
  const int pages = (menuRowCount() + kMenuRowsPerPage - 1) / kMenuRowsPerPage;
  if (page_ >= pages) page_ = 0;
  if (!menu_keep_draft_) menuEnterDraft();
  menu_keep_draft_ = false;
}

void Ui::updateSetMenu(const Snapshot& s) {
  (void)s;
  // an unchanged draft follows external saves; a changed one is kept and reported stale (Save refuses it)
  if (!parameter_changed_ && menuDraftStale()) menuEnterDraft();
  const bool run = running();
  const int n = menuRowCount();
  const int pages = (n + kMenuRowsPerPage - 1) / kMenuRowsPerPage;
  char label[48], value[40];
  for (int j = 0; j < kMenuRowsPerPage; j++) {
    const int r = menuRowAt(page_ * kMenuRowsPerPage + j);
    const int w = findWidget(0, FM_TILE0 + j);
    menu_shown_[j] = (int8_t)r;
    setFlag(0, w, F_HIDDEN, r < 0);
    if (r < 0) continue;
    FontId vf = FONT_16B;
    ufmt(label, sizeof(label), "%s", kCat322[r].label);
    menuRowValue(r, value, sizeof(value), &vf);
    setDyn(0, w, label, FONT_14, 40);
    if (fontWidth(vf,value)>132) vf=FONT_12;
    setDyn2(0, w, value, vf, 40);
    // links to read-only pages stay usable while running; anything that edits or acquires is view-only then
    const bool view_ok = kCat322[r].act == CA2_LINK && (kCat322[r].field == SC_MODEL || kCat322[r].field == SC_INFO || kCat322[r].field == SC_HELP);
    setLock(0, w, run && !view_ok);
  }
  char pg[12];
  ufmt(pg, sizeof(pg), kStrText[S_SM_PAGE_FMT], page_ + 1, pages < 1 ? 1 : pages);
  setDyn(0, findWidget(0, FM_PAGE), pg, FONT_14, 12);
  setFlag(0, findWidget(0, FM_PREV), F_DISABLED, page_ == 0);
  setFlag(0, findWidget(0, FM_NEXT), F_DISABLED, page_ + 1 >= pages);
  const int sv = findWidget(0, FM_SAVE);
  setFlag(0, sv, F_DISABLED, run || !parameter_changed_);
  setFlag(0, sv, F_LOCKED, run);
  char warn[96];
  menuWarn(warn, sizeof(warn));
  setDyn(0, findWidget(0, SM_WARN), warn, FONT_12, 80);
  const int b = findWidget(0, FM_BANNER);
  if (run) setDyn(0, b, kStrText[S_SM_LOCK], FONT_12, 80);
  else if (parameter_changed_ && menuDraftStale()) setDyn(0, b, kStrText[S_PARAM_STALE], FONT_12, 80);
  else if (parameter_changed_) setDyn(0, b, kStrText[S_SM_DIRTY], FONT_12, 80);
  else {
    // Main121: on a page that shows the escape speed row, the note says what that number is (PWM offset from neutral, not a speed)
    bool esc = false;
    for (int j = 0; j < kMenuRowsPerPage; j++) esc = esc || (menu_shown_[j] >= 0 && !strcmp(kCat322[menu_shown_[j]].key, "esc_us"));
    setDyn(0, b, kStrText[esc ? S_ESC_NOTE : S_PARAM_NOTE], FONT_12, 80);
  }
}

void Ui::menuSave(bool approved) {
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  if (menuDraftStale()) { toastStr(S_PARAM_STALE); return; }
  if (!parameter_changed_) return;
  if(!approved){
    const Settings& o=be_.settings();const Settings& d=parameter_draft_;int msg=-1;
    if(o.neutral_us!=d.neutral_us||o.invert_dir!=d.invert_dir||o.zero_offset_pa!=d.zero_offset_pa||o.pipe_addr!=d.pipe_addr||o.atm_addr!=d.atm_addr)msg=S_SM_CF_RESET;
    else if(o.spd.gain!=d.spd.gain||o.spd.tau_s!=d.spd.tau_s||o.spd.dead_s!=d.spd.dead_s)msg=S_SM_CF_MODEL;
    else if(o.spd.kp!=d.spd.kp||o.spd.ki!=d.spd.ki||o.spd.kd!=d.spd.kd)msg=S_SM_CF_PID;
    else if(o.spd.open_us!=d.spd.open_us||o.spd.close_us!=d.spd.close_us)msg=S_SM_CF_OFFSET;
    if(msg>=0){openConfirm(CA_SAVE_MENU,S_SM_CF_SAVE,nullptr,msg,S_SAVE,S_CANCEL);return;}
  }
  const SetResult result = be_.applySettings(parameter_draft_);
  if (result == SetResult::Busy && menuDraftStale()) toastStr(S_PARAM_STALE);
  else setResultToast(result);
  if (result == SetResult::Ok) menuEnterDraft();
}

void Ui::actSetMenu(int id) {
  const int n = menuRowCount();
  const int pages = (n + kMenuRowsPerPage - 1) / kMenuRowsPerPage;
  if (id == ID_BACK) {
    if (parameter_changed_) { openConfirm(CA_DISCARD_SETMENU, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); return; }
    goBack();
    return;
  }
  if (id == FM_PREV) { if (page_ > 0) page_--; return; }
  if (id == FM_NEXT) { if (page_ + 1 < pages) page_++; return; }
  if (id == FM_SAVE) { menuSave(); return; }
  if (id < FM_TILE0 || id >= FM_TILE0 + kMenuRowsPerPage) return;
  const int r = menu_shown_[id - FM_TILE0];
  if (r < 0 || r >= kCat322Count) return;
  const CatRow& c = kCat322[r];
  if (c.act == CA2_LINK) {
    const int sc = c.field;
    const bool view = sc == SC_MODEL || sc == SC_INFO || sc == SC_HELP;
    if (running() && !view) { toastStr(S_LOCK_TOAST); return; }
    if (parameter_changed_ && !view) { toastStr(S_PARAM_ZERO_DIRTY); return; }   // a work screen saves on its own
    menu_ret_page_ = (uint8_t)page_;
    if (view && parameter_changed_) menu_keep_draft_ = true;
    gotoScreen((uint8_t)sc, true);
    return;
  }
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  switch (c.act) {
    case CA2_GP: { const int code = menuEditCode(c); if (formFieldOk(code)) openEdit(code); return; }
    case CA2_ZERO: case CA2_CURZERO:
      if (parameter_changed_) { toastStr(S_PARAM_ZERO_DIRTY); return; }
      menu_ret_page_ = (uint8_t)page_;
      gotoScreen(c.act == CA2_ZERO ? SC_CALPRESS : SC_CURZERO, true);
      return;
    case CA2_NOMINAL:
      if (!parameter_draft_.ack_current_nominal) openConfirm(CA_NOMINAL_ON, S_CF_NOMINAL_TITLE, nullptr, S_CF_NOMINAL_MSG, S_OK, S_CANCEL);
      else { parameter_draft_.ack_current_nominal = false; parameter_changed_ = true; }   // switching protection back on needs no confirmation
      return;
    case CA2_SPDRESET:
      if (parameter_draft_.spd.valid) openConfirm(CA_SPD_RESET, S_SM_SPD_RESET_T, nullptr, S_SM_SPD_RESET_M, S_OK, S_CANCEL);
      return;
    default: return;
  }
}

// R322 confirmations (called from actConfirm for CA_DISCARD_SETMENU and later)
void Ui::confirm322(uint8_t act, int id) {
  closeModal();
  if (id != MD_YES) return;
  switch (act) {
    case CA_DISCARD_SETMENU: parameter_changed_ = false; menuEnterDraft(); goBack(); return;   // navigation only; nothing is written
    case CA_NOMINAL_ON:
      if (running()) { toastStr(S_LOCK_TOAST); return; }
      if (!parameter_draft_.ack_current_nominal) { parameter_draft_.ack_current_nominal = true; parameter_changed_ = true; }
      return;
    case CA_SPD_RESET:
      if (running()) { toastStr(S_LOCK_TOAST); return; }
      if (guiParameterAssign(parameter_draft_, 35, 0.0f)) parameter_changed_ = true;
      return;
    case CA_START_CURZERO: {
      if(running()){toastStr(S_T_CAL_WAIT);return;}
      const StartResult r=be_.startCalAt(CalKind::CurrentZero,touch_epoch_);
      if(r!=StartResult::Ok)startResultToast(r);
      return;
    }
    case CA_SAVE_MENU: menuSave(true);return;
    case CA_RC_UNPAIR: if(running()||be_.snapshot().state!=RunState::Stopped){conn_msg_=S_RP_RUN_GUIDE;return;} connRequestUi(ConnCmd::Unpair, nullptr, 0); return;
    case CA_WIFI_CLEAR:
      if (running()) { conn_msg_ = S_WF_RUN_REFUSE; return; }
      connRequestUi(ConnCmd::ClearWifi, nullptr, 0);
      return;
    case CA_SLOT_SWITCH: case CA_SLOT_RETRY: {
      // Commit-time recheck: another input may have started control, a STOP may have arrived, or the slot read may have changed.
      connRefresh();
      const Snapshot& s = be_.snapshot();
      if (running() || s.state != RunState::Stopped) { conn_msg_ = S_FW_M_RUN; return; }   // guidance only: the run continues
      if (be_.inputEpoch() != fw_epoch_) { conn_msg_ = S_OE_CANCEL; return; }
      if (conn_.slot_seq != fw_seq_ || strcmp(conn_.other_ver, fw_label_) || !fwActionable(s)) { conn_msg_ = S_WF_BUSY_REFUSE; return; }
      connRequestUi(ConnCmd::SlotSelect, fw_label_, strlen(fw_label_));   // the native owner re-identifies this exact label
      return;
    }
    default: return;
  }
}

// ================================================================ 모델 상태 (SC_MODEL, read-only)
static const struct { uint16_t bit; int str; } kWhy[] = {
  {kLrOpenUnmeasured, S_LR_OPEN}, {kLrCloseUnmeasured, S_LR_CLOSE}, {kLrMisfit, S_LR_MISFIT}, {kLrUnsettled, S_LR_UNSETTLED},
  {kLrBelowNoise, S_LR_NOISE}, {kLrNoNewInfo, S_LR_NOINFO}, {kLrDirectionBlocked, S_LR_DIRECTION_BLOCKED}, {kLrPressureLimit, S_LR_PLIMIT},
  {kLrUserStop, S_LR_USERSTOP}, {kLrSensor, S_LR_SENSOR}, {kLrOffsetReused, S_LR_OFFSET}, {kLrTargetReached, S_LR_TARGET},
  {kLrCurrentLimit, S_LR_CURRENT}};
static const struct { uint8_t bit; int str; } kMan[] = {
  {kMuGain, S_MU_GAIN}, {kMuTau, S_MU_TAU}, {kMuDead, S_MU_DEAD}, {kMuOffset, S_MU_OFFSET}, {kMuPid, S_MU_PID}, {kMuRate, S_MU_RATE}};

static void joinStr(char* out, int cap, const char* add) {
  const size_t n = strlen(out);
  if ((int)n >= cap - 1) return;
  ufmt(out + n, (size_t)(cap - (int)n), n ? ", %s" : "%s", add);
}

static bool readModelMeta(UiBackend& be, ModelMeta322* meta, int* evid) {
 const TuneStatus ts=be.tune();
 if(ts.phase==TunePhase::Review && ts.meta322.end!=0){*meta=ts.meta322;*evid=1;return true;}
 MetaStatus322 ms=MetaStatus322::Unknown;
 if(be.modelMeta(1,meta,&ms) && ms==MetaStatus322::Valid){*evid=2;return true;}
 *evid=-(int)ms;return false;
}
int Ui::modelPages() const {
 ModelMeta322 meta;int evid=0,n=0;
 if(readModelMeta(be_,&meta,&evid))for(const auto& w:kWhy)if(meta.reasons&w.bit)n++;
 return (n+1)/2+1; // all causes (2 per page) and one summary/offset provenance page
}

// evidence: 1 live tune result, 2 saved sidecar, <0 -(MetaStatus322) unknown; returns 1 when causes are known
int Ui::modelSummary(char* why, int wcap, char* man, int mcap, int* evid) const {
  why[0] = 0; man[0] = 0;
  ModelMeta322 meta;const bool known=readModelMeta(be_,&meta,evid);
  if(!known)return 0;
  int n=0;
  for(const auto& w:kWhy)if(meta.reasons&w.bit){if(n/2==page_)joinStr(why,wcap,kStrText[w.str]);n++;}
  if(page_==(n+1)/2){
    const Settings& st=be_.settings();
    ufmt(why,(size_t)wcap,"%s %u/%u us (%u), %s %u",kStrText[S_MO_OFF],(unsigned)st.spd.open_us,(unsigned)st.spd.close_us,(unsigned)st.spd_off,kStrText[S_MO_END],(unsigned)meta.end);
  }
  for (const auto& m : kMan) if (meta.manual & m.bit) joinStr(man, mcap, kStrText[m.str]);
  return 1;
}

void Ui::buildModel() {
  addHeader(S_MO_TITLE, true, 200);
  static const int lab[4] = {S_MO_L_SRC, S_MO_L_WHY, S_MO_L_MAN, S_MO_L_EVID};
  static const int ys[4] = {36, 60, 108, 132};
  static const int hs[4] = {22, 46, 22, 18};
  for (int k = 0; k < 4; k++) {
    int i = addW(0, K_LABEL, (uint8_t)(RO_L0 + k), 12, ys[k], 96, 20, ST_LABEL2, F_LEFT); setStr(0, i, lab[k]);
    i = addW(0, K_LABEL, (uint8_t)(RO_V0 + k), 108, ys[k], 200, hs[k], ST_LABEL, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 160);
  }
  int i=addW(0,K_BUTTON,RO_PREV,8,kFooterY,56,kBtnH,ST_BTN,0);setStr(0,i,S_PREV);
  i=addW(0,K_LABEL,RO_PAGE,64,kFooterY,56,kBtnH,ST_LABEL2,0);setDyn(0,i,"",FONT_14,12);
  i=addW(0,K_BUTTON,RO_NEXT,120,kFooterY,56,kBtnH,ST_BTN,0);setStr(0,i,S_NEXT);
}

void Ui::updateModel(const Snapshot& s) {
  (void)s;
  const int pages=modelPages();if(page_>=pages)page_=0;
  const Settings& st = be_.settings();
  static const int kSrc[6] = {S_MO_SRC_NONE, S_MO_SRC_ID, S_MO_SRC_USER, S_MO_SRC_RET, S_MO_SRC_INIT, S_MO_SRC_PART};
  const uint8_t src = st.spd_src;
  char b[160], why[160], man[64];
  ufmt(b, sizeof(b), "%s", kStrText[kSrc[src < 6 ? src : 0]]);
  if (st.spd_q) { const size_t n = strlen(b); ufmt(b + n, sizeof(b) - n, " (q %u)", (unsigned)st.spd_q); }
  setDyn(0, findWidget(0, RO_V0), b, FONT_12, 160);
  int evid = 0;
  const int known = modelSummary(why, sizeof(why), man, sizeof(man), &evid);
  setDyn(0, findWidget(0, RO_V1), known ? (why[0] ? why : kStrText[S_MO_WHY_NONE]) : kStrText[S_MO_WHY_UNKNOWN], FONT_12, 160);
  setDyn(0, findWidget(0, RO_V2), known ? (man[0] ? kStrText[S_MO_MAN_YES] : kStrText[S_MO_MAN_NONE]) : kStrText[S_MO_WHY_UNKNOWN], FONT_12, 160);
  int ev = S_MO_EV_UNKNOWN;
  if (evid == 1) ev = S_MO_EV_LIVE;
  else if (evid == 2) ev = S_MO_EV_SAVED;
  else if (evid == -(int)MetaStatus322::Torn) ev = S_MO_EV_TORN;
  else if (evid == -(int)MetaStatus322::TupleMismatch) ev = S_MO_EV_MISMATCH;
  else if (evid == -(int)MetaStatus322::VersionUnknown) ev = S_MO_EV_VERSION;
  setDyn(0, findWidget(0, RO_V3), kStrText[ev], FONT_12, 160);
  char pg[12];ufmt(pg,sizeof(pg),kStrText[S_SM_PAGE_FMT],page_+1,pages);
  setDyn(0,findWidget(0,RO_PAGE),pg,FONT_14,12);
  setFlag(0,findWidget(0,RO_PREV),F_DISABLED,page_==0);
  setFlag(0,findWidget(0,RO_NEXT),F_DISABLED,page_+1>=pages);
}

void Ui::actModel(int id) { if (id == ID_BACK) { menu_keep_draft_ = parameter_changed_; goBack(); } else if(id==RO_PREV&&page_>0)--page_;else if(id==RO_NEXT&&page_+1<modelPages())++page_; }

// ================================================================ 진단 (SC_DIAG, read-only)
static const int kDiagPages = 4, kDiagLines = 6;

void Ui::diagLine(int page, int k, int* label, char* out, int cap) const {
  const Snapshot& s = be_.snapshot();
  const Settings& st = be_.settings();
  *label = -1; out[0] = 0;
  if (page == 0) {
    switch (k) {
      case 0: *label = S_DG_PRESS; if (s.pressure_valid) fmtCm(out, cap, s.pressure_mmh2o, 1); else ufmt(out, (size_t)cap, "--"); return;
      case 1: *label = S_DG_PIPE; if (s.pressure_valid) fmtDecimals(out, cap, s.pipe_abs_pa, 0); else ufmt(out, (size_t)cap, "--"); return;
      case 2: *label = S_DG_ATM; ufmt(out, (size_t)cap, "%s", kStrText[s.atm_sensor ? S_DG_V_YES : S_DG_V_NO]); return;
      case 3: *label = S_DG_ZERO; ufmt(out, (size_t)cap, "%s", kStrText[s.zero_valid ? S_DG_V_OK : S_SM_V_NOTYET]); return;
      case 4: *label = S_DG_AGE; ufmt(out, (size_t)cap, "%lu", (unsigned long)s.pressure_age_ms); return;
      default: return;
    }
  }
  if (page == 1) {
    switch (k) {
      case 0: *label=S_DG_PIN;if(s.cur_valid)fmtDecimals(out,cap,s.cur_pin_mv,0);else ufmt(out,(size_t)cap,"--");return;
      case 1: *label=S_DG_SENSOR;if(s.cur_valid)fmtDecimals(out,cap,s.cur_pin_mv*st.cur_divider,0);else ufmt(out,(size_t)cap,"--");return;
      case 2: *label=S_DG_CURMA;if(s.cur_valid)fmtDecimals(out,cap,s.current_ma,0);else ufmt(out,(size_t)cap,"--");return;
      case 3: *label=S_DG_CURREF;ufmt(out,(size_t)cap,"%s",kStrText[st.cur_zero_acquired?S_DG_V_OK:S_DG_V_NOMINAL]);return;
      case 4: *label=S_DG_TRIP;fmtDecimals(out,cap,st.trip_ma,0);return;
      case 5: *label=S_DG_PEAK;fmtDecimals(out,cap,s.peak_ma,0);return;
      default:return;
    }
  }
  if(page==3){
    switch(k){
      case 0:*label=S_DG_CURAGE;ufmt(out,(size_t)cap,"%lu",(unsigned long)s.cur_age_ms);return;
      case 1:*label=S_DG_OPEN;ufmt(out,(size_t)cap,"%u / %lu",s.trip_open_blocked?1u:0u,(unsigned long)(s.prot_open+s.trips_open));return;
      case 2:*label=S_DG_CLOSE;ufmt(out,(size_t)cap,"%u / %lu",s.trip_close_blocked?1u:0u,(unsigned long)(s.prot_close+s.trips_close));return;
      default:return;
    }
  }
  switch (k) {
    case 0: *label = S_DG_GEN; ufmt(out, (size_t)cap, "%lu", (unsigned long)st.generation); return;
    case 1: *label = S_DG_BRIGHT; ufmt(out, (size_t)cap, "%u", (unsigned)st.brightness); return;
    case 2: *label = S_DG_MODE; ufmt(out, (size_t)cap, "%s", kStrText[S_DG_V_SPEED]); return;
    case 3: *label = S_DG_DELAY; ufmt(out, (size_t)cap, "%u", (unsigned)st.spd.delay_origin); return;
    case 4: *label = S_DG_LAW; ufmt(out, (size_t)cap, "%u", (unsigned)st.spd.law); return;
    case 5: *label = S_DG_MINUS; ufmt(out, (size_t)cap, "%u", (unsigned)st.spd_min_us); return;
    default: return;
  }
}

void Ui::buildDiag() {
  addHeader(S_DG_TITLE, true, 200);
  int i = addW(0, K_LABEL, RO_NOTE, 12, 34, 296, 16, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 72);
  for (int k = 0; k < kDiagLines; k++) {
    i = addW(0, K_LABEL, (uint8_t)(RO_L0 + k), 12, 52 + k * 20, 168, 20, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 40);
    i = addW(0, K_LABEL, (uint8_t)(RO_V0 + k), 184, 52 + k * 20, 124, 20, ST_LABEL, F_RIGHT); setDyn(0, i, "", FONT_14, 24);
  }
  i = addW(0, K_LABEL, RO_L6, 12, 174, 296, 18, ST_LABEL2, F_LEFT | F_HIDDEN); setStr(0, i, S_DG_NOTE);
  i = addW(0, K_BUTTON, RO_PREV, 8, kFooterY, 56, kBtnH, ST_BTN, 0); setStr(0, i, S_PREV);
  i = addW(0, K_LABEL, RO_PAGE, 64, kFooterY, 56, kBtnH, ST_LABEL2, 0); setDyn(0, i, "", FONT_14, 12);
  i = addW(0, K_BUTTON, RO_NEXT, 120, kFooterY, 56, kBtnH, ST_BTN, 0); setStr(0, i, S_NEXT);
}

void Ui::updateDiag(const Snapshot& s) {
  (void)s;
  static const int kPageTitle[kDiagPages] = {S_DG_P_PRESS, S_DG_P_CUR, S_DG_P_SET, S_DG_P_RUN};
  if (page_ >= kDiagPages) page_ = 0;
  setDyn(0, findWidget(0, RO_NOTE), kStrText[kPageTitle[page_]], FONT_12, 72);
  char v[32];
  for (int k = 0; k < kDiagLines; k++) {
    int lab = -1;
    diagLine(page_, k, &lab, v, sizeof(v));
    setDyn(0, findWidget(0, RO_L0 + k), lab >= 0 ? kStrText[lab] : "", FONT_12, 40);
    setDyn(0, findWidget(0, RO_V0 + k), lab >= 0 ? v : "", FONT_14, 24);
  }
  setFlag(0, findWidget(0, RO_L6), F_HIDDEN, page_ != 1);
  char pg[12];
  ufmt(pg, sizeof(pg), kStrText[S_SM_PAGE_FMT], page_ + 1, kDiagPages);
  setDyn(0, findWidget(0, RO_PAGE), pg, FONT_14, 12);
  setFlag(0, findWidget(0, RO_PREV), F_DISABLED, page_ == 0);
  setFlag(0, findWidget(0, RO_NEXT), F_DISABLED, page_ + 1 >= kDiagPages);
}

void Ui::actDiag(int id) {
  if (id == ID_BACK) { goBack(); return; }
  if (id == RO_PREV && page_ > 0) page_--;
  if (id == RO_NEXT && page_ + 1 < kDiagPages) page_++;
}

// ================================================================ 전류 기준 취득 (SC_CURZERO, work screen: STOP visible)
void Ui::buildCurZero() {
  addHeader(S_CZ_TITLE, true, 200);
  int i = addW(0, K_LABEL, CZ_STATE, 12, 34, 296, 18, ST_LABEL2, F_LEFT); setStr(0, i, S_CZ_STATE_NO);
  i = addW(0, K_LABEL, CZ_INTRO, 12, 56, 296, 60, ST_LABEL2, F_LEFT | F_WRAP); setStr(0, i, S_CZ_INTRO);
  i = addW(0, K_BAR, FM_BAR, 12, 124, 296, 6, ST_BAR, F_HIDDEN);
  i = addW(0, K_LABEL, CZ_RESULT, 12, 136, 296, 20, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_14, 64);
  i = addW(0, K_LABEL, FM_MSG, 12, 158, 296, 34, ST_WARN, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 96);
  i = addW(0, K_BUTTON, CZ_START, 8, kFooterY, kStopX - 16, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_CZ_START);
}

void Ui::updateCurZero(const Snapshot& s) {
  const CalStatus& c = be_.cal();
  const bool mine = c.kind == CalKind::CurrentZero;
  const bool runC = mine && c.phase == CalPhase::Running;
  setStr(0, findWidget(0, CZ_STATE), be_.settings().cur_zero_acquired ? S_CZ_STATE_OK : S_CZ_STATE_NO);
  int i = findWidget(0, FM_BAR);
  setFlag(0, i, F_HIDDEN, !(runC || (mine && c.phase == CalPhase::Done)));
  W(0, i).val = (int16_t)(runC && c.total ? (int)c.progress * 1000 / c.total : (mine && c.phase == CalPhase::Done ? 1000 : 0));
  char b[96], v[24];
  b[0] = 0;
  if (runC) ufmt(b, sizeof(b), kStrText[S_CP_PROGRESS], (int)c.progress, (int)c.total);
  else if (mine && c.phase == CalPhase::Done) { fmtDecimals(v, sizeof(v), c.result, 0); ufmt(b, sizeof(b), "%s mV", v); }
  else if (mine && c.phase == CalPhase::Failed) ufmt(b, sizeof(b), "%s", kStrText[S_CP_FAILED]);
  setDyn(0, findWidget(0, CZ_RESULT), b, FONT_14, 64);
  setDyn(0, findWidget(0, FM_MSG), mine && c.msg ? c.msg : "", FONT_12, 96);
  const bool lock = running() && !runC;
  i = findWidget(0, CZ_START);
  setFlag(0, i, F_HIDDEN, runC);
  setFlag(0, i, F_DISABLED, lock || s.state == RunState::Fault);
  setFlag(0, i, F_LOCKED, lock);
}

void Ui::actCurZero(int id) {
  if (id == ID_BACK) { if (be_.cal().kind == CalKind::CurrentZero && be_.cal().phase == CalPhase::Running) be_.cancelCal(); goBack(); return; }
  if (id == CZ_START) {
    if (running()) { toastStr(S_T_CAL_WAIT); return; }
    openConfirm(CA_START_CURZERO,S_CZ_TITLE,nullptr,S_PARAM_CURRENT_CONFIRM,S_OK,S_CANCEL);
  }
}

// ================================================================ 연결 (SC_CONNECT / SC_WIFI / SC_RPAIR): ConnView/connRequest only
static bool otaBusy(OtaPhase p) { return p == OtaPhase::Connecting || p == OtaPhase::Checking || p == OtaPhase::Downloading || p == OtaPhase::Verifying || p == OtaPhase::Installing || p == OtaPhase::Rebooting || p == OtaPhase::RemoteFetching; }
static bool otaCancellable(OtaPhase p) { return p == OtaPhase::Connecting || p == OtaPhase::Checking || p == OtaPhase::Downloading || p == OtaPhase::RemoteFetching; }

static int otaErrStr(OtaError e) {
  switch (e) {
    case OtaError::NotStopped: return S_OE_RUN;
    case OtaError::NoCredentials: return S_OE_CRED;
    case OtaError::NoFeedConfigured: return S_WF_R_NOFEED;
    case OtaError::WifiConnect: return S_OE_WIFI;
    case OtaError::Tls: return S_OE_TLS;
    case OtaError::Http: case OtaError::Redirect: case OtaError::Truncated: return S_OE_HTTP;
    case OtaError::RateLimited: return S_OE_RATE;
    case OtaError::NoRelease: case OtaError::NotNewer: return S_OE_NOREL;
    case OtaError::BadManifest: return S_OE_MANIFEST;
    case OtaError::WrongBoard: return S_OE_BOARD;
    case OtaError::WrongChannel: return S_OE_CHANNEL;
    case OtaError::Size: return S_OE_SIZE;
    case OtaError::Hash: return S_OE_HASH;
    case OtaError::Signature: return S_OE_SIGN;
    case OtaError::Image: return S_OE_IMAGE;
    case OtaError::Flash: return S_OE_FLASH;
    case OtaError::Cancelled: return S_OE_CANCEL;
    case OtaError::Busy: return S_OE_BUSY;
    case OtaError::Timeout: return S_OE_TIMEOUT;
    case OtaError::Storage: return S_OE_STORAGE;
    default: return S_OE_OTHER;
  }
}

static int remoteStr(const ConnView& v) {
  if (v.preparing) return S_RP_S_PREP;
  if (v.pairing) return S_RP_S_PAIRING;
  switch (v.remote) {
    case RemoteMode::Listening: return v.remote_paired ? S_RP_S_PAIRED : S_RP_S_LISTEN;
    case RemoteMode::PausedForOta: return S_RP_S_OTA;
    case RemoteMode::NoKey: return S_RP_S_NOKEY;
    case RemoteMode::Error: return S_RP_S_ERROR;
    default: return S_RP_S_OFF;
  }
}

void Ui::connRefresh() { be_.connView(&conn_); }

void Ui::connRequestUi(ConnCmd c, const char* text, size_t len) {
  if(c==ConnCmd::PairStart){pair_accept::stage(pair_accept::Requested);pair_accept::live().store(pair_accept::ui().seq.load());}
  const ConnResult r = be_.connRequest(c, text, len);
  if(c==ConnCmd::PairStart)pair_accept::live().store(0);
  switch (r) {
    case ConnResult::Ok: conn_msg_ = -1; break;
    case ConnResult::NotStopped: conn_msg_ = screen_ == SC_RPAIR ? S_RP_RUN_GUIDE : screen_ == SC_FWSLOT ? S_FW_M_RUN : S_WF_RUN_REFUSE; break;
    case ConnResult::NoPort: conn_msg_ = S_WF_NOPORT; break;
    case ConnResult::BadInput: conn_msg_ = S_SK_FAIL; break;
    case ConnResult::NoKey: conn_msg_ = S_RP_S_NOKEY; break;
    default: conn_msg_ = S_WF_BUSY_REFUSE; break;
  }
  conn_seq_ = 0xFFFFFFFFu;
  force_ = true;
}

static bool notStopped(const Snapshot& s, bool running) { return running || s.state != RunState::Stopped; }

void Ui::buildConnect() {
  addHeader(S_CN_TITLE, true, 200);
#if PC_CORE_MINIMAL && !PC_CORE_CONNECTION
  // This build has no ConnPort. Explain that directly rather than showing actionable radio or slot controls.
  int i = addW(0, K_LABEL, CN_WARN, 12, 40, 296, 26, ST_WARN, F_LEFT);
  setStr(0, i, S_WF_NOPORT);
  i = addW(0, K_LABEL, CN_WIFI, 12, 78, 296, 24, ST_LABEL2, F_LEFT);
  setStr(0, i, S_CN_WIFI);
  i = addW(0, K_LABEL, CN_RC, 12, 106, 296, 24, ST_LABEL2, F_LEFT);
  setStr(0, i, S_CN_RC);
#else
  int i = addW(0, K_ROW, CN_WIFI, 12, 36, 296, 40, ST_FLAT_ROW, 0); setStr(0, i, S_CN_WIFI); setDyn2(0, i, "", FONT_14, 40);
  i = addW(0, K_LABEL, CN_INFO, 12, 78, 296, 16, ST_LABEL2, F_LEFT); setStr(0, i, S_CN_WIFI_NOTE);
  i = addW(0, K_ROW, CN_RC, 12, 102, 296, 40, ST_FLAT_ROW, 0); setStr(0, i, S_CN_RC); setDyn2(0, i, "", FONT_14, 40);
  i = addW(0, K_LABEL, CN_RCRX, 12, 144, 296, 16, ST_LABEL2, F_LEFT); setStr(0, i, S_CN_RC_NOTE);
#if !PC_CORE_MINIMAL
  i = addW(0, K_ROW, CN_FW, 12, 162, 296, 32, ST_FLAT_ROW, 0); setStr(0, i, S_FW_TITLE); setDyn2(0, i, "", FONT_14, 40);
#endif
  // inline guidance: footer note left of the STOP quiet zone (settings-hub SH_RUNCHIP pattern)
  i = addW(0, K_LABEL, CN_WARN, 8, 198, kStopX - 16, 34, ST_WARN, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 80);
  conn_seq_ = 0xFFFFFFFFu; conn_msg_ = -1;
  connRefresh();
#endif
}

void Ui::updateConnect(const Snapshot& s) {
  (void)s;
#if !PC_CORE_MINIMAL || PC_CORE_CONNECTION
  connRefresh();
  const ConnView& v = conn_;
  char b[48];
  if (otaBusy(v.ota)) ufmt(b, sizeof(b), "%s", kStrText[S_CN_V_BUSY]); else ufmt(b, sizeof(b), "%s", kStrText[S_CN_V_OFF]);
  setDyn2(0, findWidget(0, CN_WIFI), b, FONT_14, 40);
  const int rs = remoteStr(v);
  if (rs == S_RP_S_PAIRING) ufmt(b, sizeof(b), kStrText[rs], (int)v.pair_left_s); else ufmt(b, sizeof(b), "%s", kStrText[rs]);
  setDyn2(0, findWidget(0, CN_RC), b, FONT_14, 40);
  setDyn(0, findWidget(0, CN_WARN), conn_msg_ >= 0 ? kStrText[conn_msg_] : "", FONT_12, 80);
#if !PC_CORE_MINIMAL
  char sv[24];
  if (!pcslot::shortLabel(v.cur_ver, sv, sizeof(sv))) fitInto(sv, sizeof(sv), v.cur_ver[0] ? v.cur_ver : kStrText[S_IN_UNKNOWN], FONT_14, 114);
  setDyn2(0, findWidget(0, CN_FW), sv, FONT_14, 40);
#endif
#endif
}

void Ui::actConnect(int id) {
  switch (id) {
    case ID_BACK: goBack(); return;
#if !PC_CORE_MINIMAL || PC_CORE_CONNECTION
    case CN_WIFI: gotoScreen(SC_WIFI, true); return;
    case CN_RC: gotoScreen(SC_RPAIR, true); return;
#if !PC_CORE_MINIMAL
    case CN_FW: gotoScreen(SC_FWSLOT, true); return;
#endif
#endif
    default: return;
  }
}

// ---------------------------------------------------------------- 펌웨어 버전 (the other app slot)
// Read-only view of the running and the other application slot, and one explicit, confirmed selection of the other slot.
// The slot is read once per entry and only while stopped (SlotScan; the native owner reads it under the storage reservation,
// so viewing issues no STOP and a control start made meanwhile waits and then runs).
// A selection is the label the user confirmed, re-identified by the native owner, then one restart; the selected image runs
// its own first-boot verification. Nothing here stops or cancels a run; running refuses with guidance only.
static int fwRunStr(uint8_t st) {
  switch ((pcslot::ImgState)st) {
    case pcslot::ImgState::Valid: return S_FW_V_VALID;
    case pcslot::ImgState::Pending: return S_FW_V_PENDING;
    default: return S_FW_V_NOREC;
  }
}
static int fwClassStr(uint8_t c) {
  switch ((pcslot::SlotClass)c) {
    case pcslot::SlotClass::Valid: return S_FW_V_VALID;
    case pcslot::SlotClass::NoRecord: return S_FW_V_NOREC;
    case pcslot::SlotClass::Excluded: return S_FW_V_EXCLUDED;
    default: return S_FW_V_UNUSABLE;
  }
}
static const int kFwLabels[4] = {S_FW_L_CUR, S_FW_L_CURST, S_FW_L_PREV, S_FW_L_PREVST};

bool Ui::fwActionable(const Snapshot& s) const {
  const ConnView& v = conn_;
  const pcslot::SlotClass c = (pcslot::SlotClass)v.other_class;
  return !notStopped(s, running()) && v.slot_seq != 0 && v.slot_scan == (uint8_t)pcslot::ScanPhase::Ready && !v.staged && v.other_ver[0] &&
         (c == pcslot::SlotClass::Valid || c == pcslot::SlotClass::NoRecord || c == pcslot::SlotClass::Excluded);
}

void Ui::buildFwSlot() {
  addHeader(S_FW_TITLE, true, 200);
  for (int k = 0; k < 4; k++) {   // 기기 정보 label/value/rule rows
    int i = addW(0, K_LABEL, (uint8_t)(FW_L0 + k), 12, 34 + k * 24, 84, 23, ST_LABEL2, F_LEFT); setStr(0, i, kFwLabels[k]);
    i = addW(0, K_LABEL, (uint8_t)(FW_V0 + k), 96, 34 + k * 24, 212, 23, ST_LABEL, F_RIGHT); setDyn(0, i, "", FONT_14, 40);
    addW(0, K_FILL, (uint8_t)(200 + k), 12, 57 + k * 24, 296, 1, ST_RULE, 0);
  }
  int i = addW(0, K_LABEL, FW_NOTE, 12, 134, 296, 16, ST_LABEL2, F_LEFT); setStr(0, i, S_FW_NOTE);
  i = addW(0, K_LABEL, FW_MSG, 12, 154, 296, 36, ST_WARN, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 96);
  i = addW(0, K_BUTTON, FW_ACT, 8, kFooterY, kStopX - 16, kBtnH, ST_PRIMARY, F_FX | F_DISABLED); setStr(0, i, S_FW_B_REVERT);
  conn_seq_ = 0xFFFFFFFFu; conn_msg_ = -1;
  connRefresh();
  if (!notStopped(be_.snapshot(), running())) connRequestUi(ConnCmd::SlotScan, nullptr, 0);   // one read per entry; never while running
}

void Ui::updateFwSlot(const Snapshot& s) {
  connRefresh();
  const ConnView& v = conn_;
  const bool stopped = !notStopped(s, running());
  // Any STOP (touch, button, remote) or a changed slot read voids an open selection dialog; nothing is sent.
  if (modal_ == M_CONFIRM && (confirm_act_ == CA_SLOT_SWITCH || confirm_act_ == CA_SLOT_RETRY) && (be_.inputEpoch() != fw_epoch_ || v.slot_seq != fw_seq_)) {
    closeModal(); conn_msg_ = S_OE_CANCEL;
  }
  char b[48];
  fitInto(b, sizeof(b), v.cur_ver[0] ? v.cur_ver : kStrText[S_IN_UNKNOWN], FONT_14, 212);
  setDyn(0, findWidget(0, FW_V0), b, FONT_14, 40);
  setDyn(0, findWidget(0, FW_V1), kStrText[fwRunStr(v.run_state)], FONT_14, 40);
  const pcslot::ScanPhase ph = (pcslot::ScanPhase)v.slot_scan;
  const pcslot::SlotClass c = (pcslot::SlotClass)v.other_class;
  const int v2 = findWidget(0, FW_V2), v3 = findWidget(0, FW_V3);
  int st = S_IN_UNKNOWN; uint8_t style = ST_LABEL;
  b[0] = 0;
  if (ph == pcslot::ScanPhase::Reading) st = S_FW_V_READING;
  else if (!v.slot_seq) st = stopped ? S_IN_UNKNOWN : S_FW_V_AFTERSTOP;
  else {
    if (c != pcslot::SlotClass::Unusable && v.other_ver[0]) fitInto(b, sizeof(b), v.other_ver, FONT_14, 212);
    st = fwClassStr(v.other_class);
    if (c == pcslot::SlotClass::Excluded) style = ST_WARN;
  }
  setDyn(0, v2, b[0] ? b : kStrText[S_IN_UNKNOWN], FONT_14, 40);
  setDyn(0, v3, kStrText[st], FONT_14, 40);
  if (v3 >= 0 && W(0, v3).style != style) { W(0, v3).style = style; W(0, v3).sig = 0; }
  int msg = -1;
  if (!stopped) msg = S_FW_M_RUN;                                   // shown before any tap; the run is never touched
  else if (conn_msg_ >= 0) msg = conn_msg_;
  else if (ph == pcslot::ScanPhase::Switching) msg = S_FW_M_REBOOT;
  else if (ph == pcslot::ScanPhase::SwitchFailed) msg = S_FW_M_FAIL;
  else if (ph == pcslot::ScanPhase::Ready && v.slot_seq && v.staged) msg = S_FW_M_STAGED;
  else if (ph == pcslot::ScanPhase::Ready && v.slot_seq && c == pcslot::SlotClass::Unusable) msg = S_FW_M_NOPREV;
  setDyn(0, findWidget(0, FW_MSG), msg >= 0 ? kStrText[msg] : "", FONT_12, 96);
  const int a = findWidget(0, FW_ACT);
  const bool retry = v.slot_seq && c == pcslot::SlotClass::Excluded;
  setStr(0, a, retry ? S_FW_B_RETRY : S_FW_B_REVERT);
  if (W(0, a).style != (retry ? ST_BTN : ST_PRIMARY)) { W(0, a).style = retry ? ST_BTN : ST_PRIMARY; W(0, a).sig = 0; }
  if (!stopped) setLock(0, a, true);
  else { setLock(0, a, false); setFlag(0, a, F_DISABLED, !fwActionable(s)); }
}

void Ui::actFwSlot(int id) {
  if (id == ID_BACK) { goBack(); return; }
  if (id != FW_ACT) return;
  const Snapshot& s = be_.snapshot();
  connRefresh();
  if (notStopped(s, running())) { conn_msg_ = S_FW_M_RUN; force_ = true; return; }   // guidance only: never stops a run
  if (!fwActionable(s)) return;
  const ConnView& v = conn_;
  const bool retry = (pcslot::SlotClass)v.other_class == pcslot::SlotClass::Excluded;
  char from[24], to[24], msg[200];
  if (!pcslot::shortLabel(v.cur_ver, from, sizeof(from))) fitInto(from, sizeof(from), v.cur_ver[0] ? v.cur_ver : kStrText[S_IN_UNKNOWN], FONT_14, 100);
  if (!pcslot::shortLabel(v.other_ver, to, sizeof(to))) fitInto(to, sizeof(to), v.other_ver, FONT_14, 100);
  ufmt(msg, sizeof(msg), kStrText[retry ? S_FW_CF_RT_M : S_FW_CF_M], from, to);
  snprintf(fw_label_, sizeof(fw_label_), "%s", v.other_ver); fw_seq_ = v.slot_seq; fw_epoch_ = be_.inputEpoch();
  conn_msg_ = -1;
  openConfirm(retry ? CA_SLOT_RETRY : CA_SLOT_SWITCH, retry ? S_FW_B_RETRY : S_FW_CF_T, msg, -1, retry ? S_FW_CF_RT_YES : S_FW_CF_YES, S_CANCEL);
}

// ---------------------------------------------------------------- Wi-Fi(OTA)
void Ui::buildWifi() {
  addHeader(S_WF_TITLE, true, 200);
  int i = addW(0, K_ROW, WF_SSID, 12, 34, 296, 32, ST_FLAT_ROW, 0); setStr(0, i, S_WF_SSID); setDyn2(0, i, "", FONT_14, 40);
  i = addW(0, K_ROW, WF_PSK, 12, 68, 296, 32, ST_FLAT_ROW, 0); setStr(0, i, S_WF_PSK); setDyn2(0, i, "", FONT_14, 40);
  i = addW(0, K_LABEL, WF_INFO, 12, 104, 296, 16, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 72);
  i = addW(0, K_LABEL, WF_OTA, 12, 122, 296, 20, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_14, 72);
  i = addW(0, K_BAR, WF_BAR, 12, 144, 296, 6, ST_BAR, F_HIDDEN);
  i = addW(0, K_LABEL, WF_RFW, 12, 152, 296, 16, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 72);   // remote cache result (separate from the base)
  i = addW(0, K_LABEL, WF_MSG, 12, 170, 296, 24, ST_WARN, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 96);
  i = addW(0, K_BUTTON, WF_CHECK, 8, kFooterY, 128, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_WF_CHECK);
  i = addW(0, K_BUTTON, WF_CLEAR, 140, kFooterY, kStopX - 148, kBtnH, ST_BTN, 0); setStr(0, i, S_WF_CLEAR);
  conn_seq_ = 0xFFFFFFFFu; conn_msg_ = -1;
  connRefresh();
}

void Ui::updateWifi(const Snapshot& s) {
  connRefresh();
  const ConnView& v = conn_;
  const bool stopped = !notStopped(s, running());
  const int ssidRow=findWidget(0,WF_SSID);
  if(ssidRow>=0) {
    // Match the existing flat-row value half: 18px chevron, 8px padding
    // at each edge. Shorten display text only; the stored SSID stays intact.
    char shownSsid[40];
    const int valueWidth=L_[0].w[ssidRow].r.w/2-18-16;
    fitInto(shownSsid,sizeof(shownSsid),v.wifi_ssid_set&&v.ssid_shown[0]?v.ssid_shown:kStrText[S_WF_NOT_SET],FONT_14,valueWidth,false);
    setDyn2(0,ssidRow,shownSsid,FONT_14,40);
  }
  setDyn2(0, findWidget(0, WF_PSK), kStrText[v.wifi_psk_set ? S_WF_PSK_SET : S_WF_NOT_SET], FONT_14, 40);
  char b[96];
  ufmt(b, sizeof(b), "%s %s", kStrText[S_WF_VER], v.cur_ver[0] ? v.cur_ver : "-");
  if (v.new_ver[0]) { const size_t n = strlen(b); ufmt(b + n, sizeof(b) - n, " / new %s", v.new_ver); }
  setDyn(0, findWidget(0, WF_INFO), b, FONT_12, 72);
  int st = S_WF_IDLE, msg = conn_msg_;
  switch (v.ota) {
    case OtaPhase::Connecting: st = S_WF_P_CONNECT; break;
    case OtaPhase::Checking: st = S_WF_P_CHECK; break;
    case OtaPhase::Downloading: st = S_WF_P_DOWN; break;
    case OtaPhase::Verifying: st = S_WF_P_VERIFY; break;
    case OtaPhase::Installing: st = S_WF_P_INSTALL; break;
    case OtaPhase::Rebooting: st = S_WF_P_REBOOT; break;
    case OtaPhase::RemoteFetching: st = S_WF_P_RFW; break;
    case OtaPhase::ResultLatest: st = S_WF_R_LATEST; break;
    case OtaPhase::ResultInstalled: st = S_WF_R_INSTALLED; break;
    case OtaPhase::ResultError:
      if (v.ota_err == OtaError::NoFeedConfigured) st = S_WF_R_NOFEED;
      else { st = S_WF_R_ERROR; if (msg < 0) msg = otaErrStr(v.ota_err); }
      break;
    default:
      if (!v.feed_configured) st = S_WF_NOFEED;
      else if (!v.wifi_ssid_set || !v.wifi_psk_set) st = S_WF_NOCRED;
      break;
  }
  if (st == S_WF_P_DOWN) ufmt(b, sizeof(b), kStrText[st], (int)v.ota_pct); else ufmt(b, sizeof(b), "%s", kStrText[st]);
  setDyn(0, findWidget(0, WF_OTA), b, FONT_14, 72);
  b[0] = 0;   // remote-firmware cache step of the last check (never claimed before one ran)
  switch (v.rfw_fetch) {
    case RfwFetch::Updated: case RfwFetch::Cached: ufmt(b, sizeof(b), kStrText[S_WF_RFW_SAVED], v.rfw_cached_ver[0] ? v.rfw_cached_ver : "-"); break;
    case RfwFetch::NoAsset: ufmt(b, sizeof(b), "%s", kStrText[S_WF_RFW_NOASSET]); break;
    case RfwFetch::NoStorage: ufmt(b, sizeof(b), "%s", kStrText[S_WF_RFW_NOSD]); break;
    case RfwFetch::Error: ufmt(b, sizeof(b), kStrText[S_WF_RFW_ERR], kStrText[otaErrStr(v.rfw_fetch_err)]); break;
    default: break;
  }
  setDyn(0, findWidget(0, WF_RFW), b, FONT_12, 72);
  const int bar = findWidget(0, WF_BAR);
  setFlag(0, bar, F_HIDDEN, v.ota != OtaPhase::Downloading);
  W(0, bar).val = (int16_t)(v.ota_pct > 100 ? 1000 : v.ota_pct * 10);
  if (msg < 0 && !stopped && !otaBusy(v.ota)) msg = S_WF_RUN_REFUSE;   // shown before any tap; the run is never touched
  setDyn(0, findWidget(0, WF_MSG), msg >= 0 ? kStrText[msg] : "", FONT_12, 96);
  const int ck = findWidget(0, WF_CHECK);
  setStr(0, ck, otaCancellable(v.ota) ? S_WF_CANCEL : S_WF_CHECK);
  W(0, ck).style = otaCancellable(v.ota) ? ST_BTN : ST_PRIMARY;
  setFlag(0, ck, F_DISABLED, (otaBusy(v.ota) && !otaCancellable(v.ota)) || (!otaBusy(v.ota) && (!v.feed_configured || !v.wifi_ssid_set || !v.wifi_psk_set)));
  const bool busy = otaBusy(v.ota);
  setFlag(0, findWidget(0, WF_SSID), F_DISABLED, busy);
  setFlag(0, findWidget(0, WF_PSK), F_DISABLED, busy);
  setFlag(0, findWidget(0, WF_CLEAR), F_DISABLED, busy || (!v.wifi_ssid_set && !v.wifi_psk_set));
}

void Ui::actWifi(int id) {
  const Snapshot& s = be_.snapshot();
  connRefresh();
  switch (id) {
    case ID_BACK: goBack(); return;
    case WF_SSID: openSecret(1); return;
    case WF_PSK: openSecret(2); return;
    case WF_CLEAR: openConfirm(CA_WIFI_CLEAR, S_WF_CF_CLEAR_T, nullptr, S_WF_CF_CLEAR_M, S_OK, S_CANCEL); return;
    case WF_CHECK:
      if (otaCancellable(conn_.ota)) { connRequestUi(ConnCmd::OtaCancel, nullptr, 0); return; }
      if (notStopped(s, running())) { conn_msg_ = S_WF_RUN_REFUSE; force_ = true; return; }   // guidance only: never stops a run
      connRequestUi(ConnCmd::OtaCheck, nullptr, 0);
      return;
    default: return;
  }
}

// ---------------------------------------------------------------- 리모컨
// Registration (RP_PAIR) needs the user's remote-use opt-in, not a receiver that is already switched on: either the
// persisted remote-use setting the App reports (RemoteStatus::enabled, console STATUS remote.enabled) or the radio
// owner's receiver opt-in (ConnView::remote_enabled, the RP_USE row). With the receiver OFF the owner brings it up
// only for the window and stops it on cancel/timeout (pc_radio_arb.h pairBegin/pairEnd); with neither it stays refused.
static bool pairOptIn(const ConnView& v, const RemoteStatus& r) { return v.remote_enabled || r.enabled; }
// A window that runs on such a temporary receiver: RP_USE must not ask the owner to start the receiver a second time.
static bool tempWindow(const ConnView& v) { return v.pairing && !v.remote_enabled; }

void Ui::buildRpair() {
  addHeader(S_RP_TITLE, true, 200);
  int i = addW(0, K_ROW, RP_USE, 12, 34, 296, 36, ST_FLAT_ROW, 0); setStr(0, i, S_RP_USE); setDyn2(0, i, "", FONT_14, 40);
  i = addW(0, K_LABEL, RP_KEY, 12, 76, 296, 20, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_14, 48);
  i = addW(0, K_LABEL, RP_STATE, 12, 100, 296, 20, ST_LABEL, F_LEFT); setDyn(0, i, "", FONT_14, 64);
  i = addW(0, K_LABEL, RP_FW, 12, 122, 296, 18, ST_LABEL2, F_LEFT); setDyn(0, i, "", FONT_12, 72);   // remote firmware (cache / transfer)
  i = addW(0, K_LABEL, RP_MSG, 12, 144, 296, 44, ST_WARN, F_LEFT | F_WRAP); setDyn(0, i, "", FONT_12, 96);
  i = addW(0, K_BUTTON, RP_PAIR, 8, kFooterY, 100, kBtnH, ST_PRIMARY, F_FX); setStr(0, i, S_RP_PAIR);
  i = addW(0, K_BUTTON, RP_UNPAIR, 112, kFooterY, kStopX - 120, kBtnH, ST_BTN, 0); setStr(0, i, S_RP_UNPAIR);
  conn_seq_ = 0xFFFFFFFFu; conn_msg_ = -1;
  connRefresh();
}

void Ui::updateRpair(const Snapshot& s) {
  connRefresh();
  const ConnView& v = conn_;
  const bool stopped = !notStopped(s, running());
  setDyn2(0, findWidget(0, RP_USE), kStrText[v.remote_enabled ? S_RP_USE_ON : S_RP_USE_OFF], FONT_14, 40);
  char b[96];
  ufmt(b, sizeof(b), "%s: %s", kStrText[S_RP_KEY], kStrText[v.remote_key_present ? S_RP_KEY_YES : S_RP_KEY_NO]);
  setDyn(0, findWidget(0, RP_KEY), b, FONT_14, 48);
  const int rs = remoteStr(v);
  char w[48];
  if (rs == S_RP_S_PAIRING) ufmt(w, sizeof(w), kStrText[rs], (int)v.pair_left_s); else ufmt(w, sizeof(w), "%s", kStrText[rs]);
  ufmt(b, sizeof(b), "%s: %s", kStrText[S_RP_STATE], w);
  setDyn(0, findWidget(0, RP_STATE), b, FONT_14, 64);
  {
    char f[72]; f[0] = 0;
    const bool latest = v.rfw_remote_known && v.rfw_remote_capable && v.rfw_cached && v.rfw_remote_code >= v.rfw_cached_code;
    if (v.preparing) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_CHECK]);   // PREPARING: the cached image is being checked
    else if (v.rfw == RfwXfer::Sending) ufmt(f, sizeof(f), kStrText[S_RP_FW_SEND], (int)v.rfw_pct);
    else if (v.rfw == RfwXfer::Done) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_DONE]);
    else if (v.rfw == RfwXfer::Failed) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_FAIL]);
    else if (!v.rfw_storage) ufmt(f, sizeof(f), "%s", kStrText[S_WF_RFW_NOSD]);
    else if (!v.rfw_cached) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_NONE]);
    else if (v.rfw_remote_known && !v.rfw_remote_capable) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_LEGACY]);
    else if (latest) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_LATEST]);
    else if (v.pairing) ufmt(f, sizeof(f), "%s", kStrText[S_RP_FW_PREPARED]);   // READY: the image of this window was checked
    else ufmt(f, sizeof(f), kStrText[S_RP_FW_READY], v.rfw_cached_ver[0] ? v.rfw_cached_ver : "-");
    setDyn(0, findWidget(0, RP_FW), f, FONT_12, 72);
  }
  const bool fw_busy = v.rfw == RfwXfer::Sending;   // the transfer holds the radio and the motor-safe gate
  const bool optin = pairOptIn(v, be_.remote());
  int msg = conn_msg_;
  if (msg < 0 && !optin) msg = S_RP_OFF_GUIDE;
  else if (msg < 0 && !stopped && !v.pairing && !v.preparing) msg = S_RP_RUN_GUIDE;
  else if (msg < 0 && v.preparing) msg = S_RP_PREP_GUIDE;   // not yet: no D3 action before READY
  else if (msg < 0 && v.pairing) msg = S_RP_READY_GUIDE;
  setDyn(0, findWidget(0, RP_MSG), msg >= 0 ? kStrText[msg] : "", FONT_12, 96);
  const int pb = findWidget(0, RP_PAIR);
  setStr(0, pb, v.preparing ? S_RP_PREP_CANCEL : v.pairing ? S_RP_PAIR_STOP : S_RP_PAIR);   // the same button cancels the preparation
  W(0, pb).style = (v.pairing || v.preparing) ? ST_BTN : ST_PRIMARY;
  setFlag(0, pb, F_DISABLED, fw_busy || (!optin && !v.pairing && !v.preparing));
  setFlag(0, findWidget(0, RP_UNPAIR), F_DISABLED, fw_busy || v.preparing || (!v.remote_paired && !v.remote_key_present));
  setFlag(0, findWidget(0, RP_USE), F_DISABLED, fw_busy || v.preparing || tempWindow(v));
}

void Ui::actRpair(int id) {
  const Snapshot& s = be_.snapshot();
  connRefresh();
  if(id==RP_PAIR)pair_accept::context(W(0,findWidget(0,RP_PAIR)).flags,
    (conn_.remote_enabled?1u:0u)|(conn_.pairing?2u:0u)|(conn_.rfw==RfwXfer::Sending?4u:0u)|8u,conn_.seq);
  switch (id) {
    case ID_BACK: goBack(); return;
    case RP_USE: case RP_PAIR: case RP_UNPAIR: if (conn_.rfw == RfwXfer::Sending) {if(id==RP_PAIR)pair_accept::stage(pair_accept::Transfer);return;} break;   // (also disabled) never touch the radio mid-transfer
    default: break;
  }
  if (id == RP_USE && (tempWindow(conn_) || conn_.preparing)) return;   // (also disabled) the window's temporary receiver is already up
  switch (id) {
    case RP_USE: connRequestUi(conn_.remote_enabled ? ConnCmd::RemoteDisable : ConnCmd::RemoteEnable, nullptr, 0); return;   // explicit opt-in/out
    case RP_PAIR:
      if (conn_.pairing || conn_.preparing) { connRequestUi(ConnCmd::PairCancel, nullptr, 0); return; }   // 페어링 중지 / 준비 취소
      if (!pairOptIn(conn_, be_.remote())) { pair_accept::stage(pair_accept::Off);conn_msg_ = S_RP_OFF_GUIDE; force_ = true; return; }
      if (notStopped(s, running())) { pair_accept::stage(pair_accept::NotStopped);conn_msg_ = S_RP_RUN_GUIDE; force_ = true; return; }   // guidance only: no stop, no epoch cancel
      connRequestUi(ConnCmd::PairStart, nullptr, 0);
      return;
    case RP_UNPAIR: if (conn_.preparing) return; openConfirm(CA_RC_UNPAIR, S_RP_CF_UNPAIR_T, nullptr, S_RP_CF_UNPAIR_M, S_RP_UNPAIR, S_CANCEL); return;
    default: return;
  }
}

// ================================================================ secret keyboard (M_SECRET): Wi-Fi SSID (shown) / PSK (masked)
// Dedicated buffers (ssid_buf_ / psk_buf_), never the 24 B filename buffer. The PSK is only ever drawn as '*', handed to the
// owner once by connRequest(SetPsk) and wiped (volatile) on confirm, cancel and every close.
static const char kSymRow0[] = "!@#$%^&*()-";
static const char kSymRow1[] = "_=+[]{};:'\"";
static const char kSymRow2[] = ",.<>/?\\|`~";
static const char kLetRow[3][11] = {"qwertyuiop", "asdfghjkl", "zxcvbnm"};
static char gSecKey[128][2];
static bool gSecKeyInit = false;

static void secWipe(char* p, size_t n) { volatile char* v = p; while (n--) *v++ = 0; }

void Ui::secretWipe() {
  secWipe(ssid_buf_, sizeof(ssid_buf_));
  secWipe(psk_buf_, sizeof(psk_buf_));
  secWipe(sec_view_, sizeof(sec_view_));
  ssid_len_ = 0; psk_len_ = 0;
}

void Ui::openSecret(int kind) {
  if(notStopped(be_.snapshot(),running())){conn_msg_=S_WF_RUN_REFUSE;force_=true;return;}
  if (!gSecKeyInit) { for (int c = 0; c < 128; c++) { gSecKey[c][0] = (char)c; gSecKey[c][1] = 0; } gSecKeyInit = true; }
  closeToast();
  secretWipe();
  sec_kind_ = (uint8_t)kind; sec_page_ = 0; sec_msg_ = -1;
  modal_ = M_SECRET;
  secretRefresh();
}

void Ui::secretRefresh() {
  if (modal_ != M_SECRET) return;
  // (re)build the key layer for the current page; ids are the characters each key types
  openLayer(1, rcMake(0, 0, kScreenW, kScreenH), C_BG, C_BG, 0, true);
  int i = addW(1, K_CHIP, KY_DISPLAY, 4, 2, 250, 32, ST_CHIP, F_LEFT); setDyn(1, i, "", FONT_16B, 72);
  i = addW(1, K_LABEL, KY_COUNT, 258, 2, 58, 32, ST_LABEL2, F_RIGHT); setDyn(1, i, "", FONT_12, 12);
  for (int c = 0; c < 10; c++) {
    const char ch = (char)('0' + (c + 1) % 10);
    i = addW(1, K_BUTTON, (uint8_t)ch, 1 + c * 32, 36, 30, 32, ST_BTN, 0); setPtr(1, i, gSecKey[(int)ch], FONT_16B);
  }
  if (sec_page_ < 2) {
    for (int r = 0; r < 3; r++) {
      const int n = (int)strlen(kLetRow[r]);
      const int x0 = r == 0 ? 1 : (r == 1 ? 17 : 1);
      for (int c = 0; c < n; c++) {
        char ch = kLetRow[r][c];
        if (sec_page_ == 1) ch = (char)(ch - 32);
        i = addW(1, K_BUTTON, (uint8_t)ch, x0 + c * 32, 70 + r * 34, 30, 32, ST_BTN, 0); setPtr(1, i, gSecKey[(int)ch], FONT_16B);
      }
    }
    i = addW(1, K_BUTTON, KY_SHIFT, 225, 138, 44, 32, ST_BTN, 0); setStr(1, i, S_KB_SHIFT);
    setFlag(1, i, F_ON, sec_page_ == 1);
  } else {
    const char* rows[3] = {kSymRow0, kSymRow1, kSymRow2};
    for (int r = 0; r < 3; r++) {
      const int n = (int)strlen(rows[r]);
      const int pitch = r == 2 ? 27 : (n > 10 ? 29 : 32), w = pitch - 2;
      for (int c = 0; c < n; c++) {
        const char ch = rows[r][c];
        i = addW(1, K_BUTTON, (uint8_t)ch, 1 + c * pitch, 70 + r * 34, w, 32, ST_BTN, 0); setPtr(1, i, gSecKey[(int)ch], FONT_16B);
      }
    }
  }
  i = addW(1, K_BUTTON, KY_SYM, 1, 172, 56, 32, ST_BTN, 0); setStr(1, i, sec_page_ == 2 ? S_SK_ABC : S_SK_SYM);
  i = addW(1, K_BUTTON, KY_SPACE, 59, 172, 96, 32, ST_BTN, 0); setStr(1, i, S_SK_SPACE);
  i = addW(1, K_BUTTON, KY_BS, 157, 172, 38, 32, ST_BTN, 0); setStr(1, i, S_KB_BS);
  i = addW(1, K_BUTTON, KY_CLEAR, 1, 206, 92, 32, ST_BTN, 0); setStr(1, i, S_KB_CLEAR);
  i = addW(1, K_BUTTON, KY_CANCEL, 95, 206, 100, 32, ST_BTN, 0); setStr(1, i, S_CANCEL);
  i = addW(1, K_BUTTON, KY_OK, 270, 138, 50, 32, ST_PRIMARY, F_FX); setStr(1, i, S_KB_OK);
  // display: the SSID as typed, the PSK as one '*' per character (the secret itself is never handed to the renderer)
  const bool psk = sec_kind_ == 2;
  const int len = psk ? psk_len_ : ssid_len_;
  if (psk) { for (int k = 0; k < psk_len_ && k < kPskMax; k++) sec_view_[k] = '*'; sec_view_[psk_len_ < kPskMax ? psk_len_ : kPskMax] = 0; }
  else { memcpy(sec_view_, ssid_buf_, sizeof(ssid_buf_)); sec_view_[kSsidMax] = 0; }
  const int d = findWidget(1, KY_DISPLAY);
  if (sec_msg_ >= 0) { setStr(1, d, sec_msg_); W(1, d).style = ST_CHIP_WARN; }
  else if (len == 0) { setStr(1, d, psk ? S_SK_HINT_PSK : S_SK_HINT_SSID); W(1, d).style = ST_CHIP; }
  else { char t[80]; fitInto(t, sizeof(t), sec_view_, FONT_16B, 240, true); setDyn(1, d, t, FONT_16B, 72); W(1, d).style = ST_PLABEL; secWipe(t, sizeof(t)); }
  char c[16];
  ufmt(c, sizeof(c), kStrText[S_KB_COUNT_FMT], len, psk ? kPskMax : kSsidMax);
  setDyn(1, findWidget(1, KY_COUNT), c, FONT_12, 12);
  force_ = true;
}

void Ui::actSecret(int id) {
  const bool psk = sec_kind_ == 2;
  char* buf = psk ? psk_buf_ : ssid_buf_;
  int& len = psk ? psk_len_ : ssid_len_;
  const int mx = psk ? kPskMax : kSsidMax;
  sec_msg_ = -1;
  if ((id > 0x20 && id < 0x7F) || id == KY_SPACE) {
    if (len >= mx) sec_msg_ = S_SK_ERR_FULL;
    else { buf[len++] = id == KY_SPACE ? ' ' : (char)id; buf[len] = 0; }
  } else switch (id) {
    case KY_BS: if (len > 0) buf[--len] = 0; break;
    case KY_CLEAR: secWipe(buf, (size_t)mx + 1); len = 0; break;
    case KY_SHIFT: sec_page_ = sec_page_ == 1 ? 0 : 1; break;
    case KY_SYM: sec_page_ = sec_page_ == 2 ? 0 : 2; break;
    case KY_CANCEL: secretWipe(); sec_kind_ = 0; closeModal(); return;
    case KY_OK:
      if (psk ? (len < kPskMin || len > kPskMax) : (len < 1 || len > kSsidMax)) { sec_msg_ = psk ? S_SK_ERR_PSK : S_SK_ERR_SSID; break; }
      if(notStopped(be_.snapshot(),running())){secretWipe();sec_kind_=0;closeModal();conn_msg_=S_WF_RUN_REFUSE;return;}
      connRequestUi(psk ? ConnCmd::SetPsk : ConnCmd::SetSsid, buf, (size_t)len);   // the owner copies; we keep nothing
      secretWipe(); sec_kind_ = 0;
      closeModal();
      if (conn_msg_ >= 0) conn_msg_ = S_SK_FAIL;
      return;
    default: break;
  }
  secretRefresh();
}

}  // namespace pc
