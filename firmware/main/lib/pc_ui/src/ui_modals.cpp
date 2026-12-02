// ui_modals.cpp -- modal layer: confirm dialog, edit panel (stepper/choice), numeric keypad, ASCII name keyboard,
// save dialog, and the latched-fault dialog (layer 2). All modals keep STOP visible and active (STOP is outside layers).
#include "pc_ui.h"
#include "ui_util.h"
#include "ui_ids.h"
#include "ui_numfmt.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

namespace pc {
using namespace ui;

static const Rect kDlg = {8, 36, 304, 140};

void Ui::closeModal() {
  keypad_direct_ = false;   // R22J176: never outlives its dialog
  if (modal_ == M_SECRET) { secretWipe(); sec_kind_ = 0; }   // R322: every close path zeroises the secret buffers
  if (modal_ == M_NONE) return;
  modal_ = M_NONE;
  closeLayer(1);
  force_ = true;
}

void Ui::actModal(int id) {
  switch (modal_) {
    case M_CONFIRM: actConfirm(id); break;
    case M_EDIT: actEdit(id); break;
    case M_KEYPAD: actKeypad(id); break;
    case M_KEYBOARD: actKeyboard(id); break;
    case M_SECRET: actSecret(id); break;   // R322
    case M_SAVE: actSave(id); break;
    default: break;
  }
}

// ---------------------------------------------------------------- confirm
void Ui::openConfirm(uint8_t act, int titleStr, const char* msg, int msgStr, int yesStr, int noStr) {
  modal_ = M_CONFIRM;
  confirm_act_ = act;
  openLayer(1, kDlg, C_PANEL, C_LINE, 2, true);
  int i = addW(1, K_LABEL, MD_TITLE, 16, 42, 288, 24, ST_PLABEL, F_LEFT); setStr(1, i, titleStr);
  i = addW(1, K_LABEL, MD_MSG, 16, 68, 288, 58, ST_PLABEL2, F_LEFT | F_WRAP);
  if (msg) setDyn(1, i, msg, FONT_14, 200); else setStr(1, i, msgStr);   // 200: three Korean UTF-8 lines (펌웨어 버전 ~180 B)
  const uint16_t fl = (act == CA_OPEN_PROGRAM || act == CA_DISCARD_LOAD) ? (uint16_t)F_LOAD : (uint16_t)F_FX;
  i = addW(1, K_BUTTON, MD_NO, 16, 132, 136, 38, ST_BTN, 0); setStr(1, i, noStr);
  i = addW(1, K_BUTTON, MD_YES, 160, 132, 144, 38, ST_PRIMARY, fl); setStr(1, i, yesStr);
}

void Ui::actConfirm(int id) {
  const uint8_t act = confirm_act_;
  if (act >= CA_DISCARD_SETMENU) { if (id == MD_YES || id == MD_NO) confirm322(act, id); return; }   // R322 (ui_settings322.cpp)
  if (id == MD_NO) {
    closeModal();
    if (act == CA_OVERWRITE) openSave();
    return;
  }
  if (id != MD_YES) return;
  // another input source may have started control while the confirmation was open: recheck at commit time
  if (running() && act != CA_UNPAIR) { toastStr(S_LOCK_TOAST); return; }
  closeModal();
  char path[kPathMax + kNameMax + 4];
  switch (act) {
    case CA_OPEN_PROGRAM:
      if (be_.programDirty()) openConfirm(CA_DISCARD_LOAD, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP);
      else openProgramPath(pending_name_);
      break;
    case CA_DISCARD_LOAD: openProgramPath(pending_name_); break;
    case CA_DELETE: {
      if (loaded_dir_[0]) ufmt(path, sizeof(path), "%s/%s", loaded_dir_, loaded_name_); else ufmt(path, sizeof(path), "%s", loaded_name_);
      FileResult r = be_.deleteProgram(path);
      if (r == FileResult::Ok) { be_.discardProgram(); loaded_name_[0] = 0; goBack(); toastStr(S_T_DELETED); }
      else fileResultToast(r);
      break;
    }
    case CA_DISCARD_BACK:
      if (screen_ == SC_RECORD) { be_.discardProgram(); rec_mode_ = 0; goBack(); }
      else {
        be_.discardProgram();
        if (!editor_fresh_ && loaded_name_[0]) {          // restore the originally opened file
          if (loaded_dir_[0]) ufmt(path, sizeof(path), "%s/%s", loaded_dir_, loaded_name_); else ufmt(path, sizeof(path), "%s", loaded_name_);
          be_.loadProgram(path);
        }
        goBack();
      }
      toastStr(S_T_DISCARDED);
      break;
    case CA_DISCARD_SETUP:setup_confirmed_=true;actSetup(ST_POINTS);break;
    case CA_DISCARD_NEW_KNOT: enterEditor(SC_KNOT, true); break;
    case CA_DISCARD_NEW_WAVE: enterEditor(SC_WAVE, true); break;
    case CA_DISCARD_AGAIN: case CA_DISCARD_RECORD:
      be_.discardProgram(); rec_mode_ = 0; rebuildScreen(); toastStr(S_T_DISCARDED);
      break;
    case CA_DISCARD_STARTRECORD: {
      be_.discardProgram();
      StartResult r = be_.startRecord();
      if (r == StartResult::Ok) { rec_mode_ = 1; rebuildScreen(); } else startResultToast(r);
      break;
    }
    case CA_OVERWRITE: doSave(true); break;
    case CA_UNPAIR: be_.unpair(); break;
    case CA_CURRENT_ZERO: {StartResult r=be_.startCalAt(CalKind::CurrentZero,touch_epoch_);if(r!=StartResult::Ok)startResultToast(r);break;}
    case CA_ACK_NOMINAL: break;
    case CA_RESET_SETTINGS:{SetResult result=be_.resetSettingsChecked();if(result==SetResult::Ok)toastStr(S_T_RESET_OK);else setResultToast(result);break;}
    default: break;
  }
}

// ---------------------------------------------------------------- edit panel
static void roundDec(float* v, int dec) {
  if (decIsSig(dec)) return;   // R322: do not decimal-quantize float32 coefficients
  float p = 1.0f;
  for (int i = 0; i < dec && i < 15; i++) p *= 10.0f;
  *v = roundf(*v * p) / p;
}

static void fmtVal(const Ui* ui, char* out, int cap, float v, int dec) {
  (void)ui;
  fmtNum(out, cap, v, dec);   // R322: fixed decimal, 9-significant coefficient mode (ui_numfmt.h)
}
// Main118: the editor's text of a value / bound / step; pressure fields (EditSpec::cm) show cmH2O text of their canonical mmH2O value.
static void editText(const EditSpec& sp, char* out, int cap, float v) { if (sp.cm) fmtCm(out, cap, v, sp.decimals); else fmtVal(nullptr, out, cap, v, sp.decimals); }
static void boundText(const EditSpec& sp, char* out, int cap, float v) { if (sp.cm) fmtCmShortest(out, cap, v); else fmtShortest(out, cap, v); }

bool Ui::openEdit(int field) {
  float cur = 0;
  EditSpec sp;
  if (!formBindEdit()) return false;      // R22J176: bound to the program view before its spec is read
  if (!formSpec(field, &sp, &cur)) { edit_bound_ = false; return false; }
  if (edit_bound_ && (be_.programPublication() != edit_pub_ || formLayout() != edit_layout_)) { edit_bound_ = false; formRelayout(); return false; }
  if (screen_ != SC_MANUAL && !formEditable()) { edit_bound_ = false; toastStr(S_LOCK_TOAST); return false; }
  if (!finiteVal(sp.minv)) sp.minv = 0;
  if (!finiteVal(sp.maxv) || sp.maxv < sp.minv || sp.maxv > 1e9f) sp.maxv = sp.minv;
  cur = (sp.kind == 0) ? ((screen_==SC_CONTROL||screen_==SC_SETMENU)?cur:safeClamp(cur, sp.minv, sp.maxv)) : safeClamp(cur, 0, (float)(sp.nopt - 1));
  spec_ = sp;
  edit_field_ = field;
  if(screen_==SC_SETMENU)menu_edit_generation_=be_.settings().generation;
  edit_val_ = cur;
  edit_step_ = 0;
  // Numeric drafts may deliberately retain an invalid/unmeasured value so
  // that Cancel and store validation do not silently replace it. Only a
  // bounded choice field needs an integer option index.
  edit_choice_ = sp.kind == 0 ? 0 : (int)(cur + 0.5f);
  buildEditLayer();
  return true;
}

void Ui::buildEditLayer() {
  modal_ = M_EDIT;
  openLayer(1, kDlg, C_PANEL, C_EDITRED, 2, true);
  char cap[48];
  if (screen_ == SC_MANUAL) ufmt(cap, sizeof(cap), "%s", kStrText[S_MAN_TARGET]); else if(screen_==SC_CONTROL&&edit_field_==35)ufmt(cap,sizeof(cap),"%s",kStrText[S_PARAM_SPD_RESET_EDIT]); else formLabel(edit_field_, cap, sizeof(cap));
  int i = addW(1, K_LABEL, ED_TITLE, 16, 40, 168, 18, ST_PLABEL2, F_LEFT); setDyn(1, i, cap, FONT_12, 48);
  if (spec_.kind == 0) {
    char lo[32], hi[32], r[80];
    boundText(spec_, lo, sizeof(lo), spec_.minv);
    boundText(spec_, hi, sizeof(hi), spec_.maxv);
    ufmt(r, sizeof(r), "%s ~ %s", lo, hi);
    if(screen_==SC_CONTROL){if(spec_.cm)ufmt(r,sizeof(r),"%s..%s",lo,hi);else ufmt(r,sizeof(r),"%g..%g",(double)spec_.minv,(double)spec_.maxv);}
    i = addW(1, K_LABEL, ED_RANGE, 188, 40, 116, 18, ST_PLABEL2, F_RIGHT); setDyn(1, i, r, FONT_12, 48);
    i = addW(1, K_BUTTON, ED_MINUS, 16, 62, 52, 44, ST_BTN, 0); setStr(1, i, S_EP_MINUS);
    i = addW(1, K_LABEL, ED_VALUE, 72, 62, (screen_==SC_CONTROL||screen_==SC_SETMENU)?176:76, 44, ST_PLABEL, F_RIGHT); setDyn(1, i, "", FONT_20B, 40);
    i = addW(1, K_LABEL, ED_UNIT, 156, 62, 92, 44, ST_PLABEL2, (screen_==SC_CONTROL||screen_==SC_SETMENU)?F_HIDDEN:F_LEFT);
    if (spec_.unit != kNoStr) setStr(1, i, spec_.unit); else setPtr(1, i, "", FONT_16);
    i = addW(1, K_BUTTON, ED_PLUS, 252, 62, 52, 44, ST_BTN, 0); setStr(1, i, S_EP_PLUS);
    i = addW(1, K_LABEL, ED_STEPCAP, 16, 112, 40, 28, ST_PLABEL2, F_LEFT); setStr(1, i, S_EP_STEP);
    for (int k = 0; k < spec_.nsteps && k < 3; k++) {
      char nb[12];
      boundText(spec_, nb, sizeof(nb), spec_.step[k]);
      i = addW(1, K_BUTTON, (uint8_t)(ED_STEP0 + k), 60 + k * 62, 111, 58, 28, ST_BTN, F_DENSE);
      setDyn(1, i, nb, FONT_16, 12);
    }
    i = addW(1, K_BUTTON, ED_KEYPAD, 16, 142, 96, 32, ST_BTN, 0); setStr(1, i, S_EP_KEYPAD);
    i = addW(1, K_BUTTON, ED_CANCEL, 116, 142, 92, 32, ST_BTN, 0); setStr(1, i, S_CANCEL);
    i = addW(1, K_BUTTON, ED_OK, 212, 142, 92, 32, ST_PRIMARY, F_FX); setStr(1, i, S_OK);
  } else {
    for (int k = 0; k < spec_.nopt && k < 3; k++) {
      i = addW(1, K_BUTTON, (uint8_t)(ED_OPT0 + k), 16 + k * 152, 66, 136, 48, ST_BTN, 0);
      setStr(1, i, spec_.opt[k]);
    }
    i = addW(1, K_BUTTON, ED_CANCEL, 116, 142, 92, 32, ST_BTN, 0); setStr(1, i, S_CANCEL);
    i = addW(1, K_BUTTON, ED_OK, 212, 142, 92, 32, ST_PRIMARY, F_FX); setStr(1, i, S_OK);
  }
  editRefresh();
}

void Ui::editRefresh() {
  if (modal_ != M_EDIT) return;
  char v[32];
  if (spec_.kind == 0) {
    editText(spec_, v, sizeof(v), edit_val_);
    setDyn(1, findWidget(1, ED_VALUE), v, decIsSig(spec_.decimals)?FONT_16B:FONT_20B, 40);
    for (int k = 0; k < spec_.nsteps && k < 3; k++) setFlag(1, findWidget(1, ED_STEP0 + k), F_ON, k == edit_step_);
    setFlag(1, findWidget(1, ED_MINUS), F_DISABLED, edit_val_ <= spec_.minv);
    setFlag(1, findWidget(1, ED_PLUS), F_DISABLED, edit_val_ >= spec_.maxv);
  } else {
    for (int k = 0; k < spec_.nopt && k < 3; k++) setFlag(1, findWidget(1, ED_OPT0 + k), F_ON, k == edit_choice_);
  }
}

void Ui::editCommit(float v, int choice) {
  if(screen_==SC_SETMENU && (be_.settings().generation!=menu_edit_generation_ || parameter_generation_!=menu_edit_generation_)){toastStr(S_PARAM_STALE);return;} // stale dialog must never write into a refreshed draft
  if (screen_ != SC_MANUAL && running()) { toastStr(S_LOCK_TOAST); return; }

  if (screen_ == SC_MANUAL) {
    manual_target_ = v;
    be_.setTarget(manual_target_);
    return;
  }
  formApply(edit_field_, v, choice);
}

void Ui::actEdit(int id) {
  switch (id) {
    case ED_CANCEL: closeModal(); break;
    case ED_OK: {
      const float v = edit_val_;
      const int ch = edit_choice_;
      closeModal();
      editCommit(v, ch);
      break;
    }
    case ED_MINUS: case ED_PLUS: {
      const float st = spec_.step[edit_step_];
      float v = edit_val_ + (id == ED_PLUS ? st : -st);
      if (v > spec_.maxv) v = spec_.maxv;
      if (v < spec_.minv) v = spec_.minv;
      roundDec(&v, spec_.decimals);
      edit_val_ = v;
      editRefresh();
      break;
    }
    case ED_STEP0: case ED_STEP1: case ED_STEP2:
      if (id - ED_STEP0 < spec_.nsteps) edit_step_ = id - ED_STEP0;
      editRefresh();
      break;
    case ED_OPT0: case ED_OPT1: case ED_OPT2:
      edit_choice_ = id - ED_OPT0;
      editRefresh();
      break;
    case ED_KEYPAD: openKeypad(); break;
    default: break;
  }
}

// ---------------------------------------------------------------- keypad
static const char kDigitStr[10][2] = {{'0', 0}, {'1', 0}, {'2', 0}, {'3', 0}, {'4', 0}, {'5', 0}, {'6', 0}, {'7', 0}, {'8', 0}, {'9', 0}};
static const char kDotStr[2] = {'.', 0};

void Ui::openKeypad() {
  closeToast();                 // full-screen entry screens use inline messages only
  modal_ = M_KEYPAD;
  kp_buf_[0] = 0; kp_len_ = 0; kp_msg_ = -1;
  openLayer(1, rcMake(0, 0, kScreenW, kScreenH), C_BG, C_BG, 0, true);
  int i = addW(1, K_CHIP, KY_DISPLAY, 4, 4, 224, 32, ST_CHIP, F_RIGHT); setDyn(1, i, "", FONT_20B, 40);
  char lo[32], hi[32], r[80];
  boundText(spec_, lo, sizeof(lo), spec_.minv);
  boundText(spec_, hi, sizeof(hi), spec_.maxv);
  ufmt(r, sizeof(r), kStrText[S_KP_RANGE], lo, hi);
  i = addW(1, K_LABEL, KY_UNIT, 232, 4, 84, 20, ST_LABEL2, F_LEFT);
  if (spec_.unit != kNoStr) setStr(1, i, spec_.unit); else setPtr(1, i, "", FONT_16);
  i = addW(1, K_LABEL, KY_RANGE, 232, 28, 84, 50, ST_LABEL2, F_LEFT | F_WRAP); setDyn(1, i, r, FONT_12, 48);
  i = addW(1, K_LABEL, KY_MSG, 232, 82, 84, 52, ST_WARN, F_LEFT | F_WRAP); setDyn(1, i, "", FONT_12, 48);
  i = addW(1, K_BUTTON, KY_CANCEL, 236, 138, 76, 38, ST_BTN, 0); setStr(1, i, S_CANCEL);
  // keys: C <- OK / 1 2 3 / 4 5 6 / 7 8 9 / +- 0 .
  static const int kids[15] = {KY_CLEAR, KY_BS, KY_OK, '1', '2', '3', '4', '5', '6', '7', '8', '9', KY_SIGN, '0', '.'};
  for (int k = 0; k < 15; k++) {
    const int col = k % 3, row = k / 3;
    const int id = kids[k];
    const bool ok = (id == KY_OK);
    i = addW(1, K_BUTTON, (uint8_t)id, 4 + col * 76, 40 + row * 38, row==4&&col==2?kStopX-160:72, 34, ok ? ST_PRIMARY : ST_BTN, ok ? F_FX : 0);
    if (id == KY_CLEAR) setStr(1, i, S_KP_C);
    else if (id == KY_BS) setStr(1, i, S_KP_BS);
    else if (id == KY_OK) setStr(1, i, S_KP_OK);
    else if (id == KY_SIGN) setStr(1, i, S_KP_SIGN);
    else if (id == '.') setPtr(1, i, kDotStr, FONT_16B);
    else setPtr(1, i, kDigitStr[id - '0'], FONT_16B);
  }
  keypadRefresh();
}

void Ui::keypadRefresh() {
  if (modal_ != M_KEYPAD) return;
  const int d = findWidget(1, KY_DISPLAY);
  if (kp_len_ > 0) { setDyn(1, d, kp_buf_, FONT_20B, 40); W(1, d).style = ST_PLABEL; }
  else {
    char v[32];
    editText(spec_, v, sizeof(v), edit_val_);
    setDyn(1, d, v, FONT_20B, 40);
    W(1, d).style = ST_CHIP;     // dim placeholder = current value
  }
  const int m = findWidget(1, KY_MSG);
  if (kp_msg_ >= 0) setStr(1, m, kp_msg_); else setPtr(1, m, "", FONT_12);
}

bool Ui::keypadParse(float* out, int* msg) const {
  // Main118: a cmH2O entry becomes its mmH2O text first (decimal point moved), then the unchanged parser and field precision apply
  char mm[40];
  const char* text = kp_buf_;
  if (spec_.cm) { if (!textCmToMm(kp_buf_, mm, sizeof(mm))) { *msg = S_KP_ERR_FORM; return false; } text = mm; }
  const int err = kpParseText(text, decIsSig(spec_.decimals) ? kKpMaxDec : spec_.decimals, spec_.minv, spec_.maxv, spec_.quant, out);
  static const int str[] = {-1, S_KP_ERR_EMPTY, S_KP_ERR_FORM, S_KP_ERR_NEG, S_KP_ERR_DECN, S_KP_ERR_RANGE, S_KP_ERR_QUANT};
  *msg = err >= 0 && err <= KP_QUANT ? str[err] : S_KP_ERR_FORM;
  return err == KP_OK;
}

void Ui::actKeypad(int id) {
  kp_msg_ = -1;
  const int maxChars = decIsSig(spec_.decimals) ? kKpMaxChars : kKpPlainChars;
  if (id >= '0' && id <= '9') {
    if (kp_len_ >= maxChars) kp_msg_ = S_KP_ERR_LEN;
    else if (kp_len_ == 1 && kp_buf_[0] == '0') { kp_buf_[0] = (char)id; }
    else if (kp_len_ == 2 && kp_buf_[0] == '-' && kp_buf_[1] == '0') { kp_buf_[1] = (char)id; }
    else { kp_buf_[kp_len_++] = (char)id; kp_buf_[kp_len_] = 0; }
  } else switch (id) {
    case '.':
      if (spec_.decimals == 0 && !spec_.cm) { kp_msg_ = S_KP_ERR_DEC; break; }   // Main118: cm text has one more decimal than mm
      { bool has = false; for (int i = 0; i < kp_len_; i++) if (kp_buf_[i] == '.') has = true;
        if (has) { kp_msg_ = S_KP_ERR_FORM; break; }
        if (kp_len_ + ((kp_len_ == 0 || (kp_len_ == 1 && kp_buf_[0] == '-')) ? 2 : 1) > maxChars) { kp_msg_ = S_KP_ERR_LEN; break; }
        if (kp_len_ == 0 || (kp_len_ == 1 && kp_buf_[0] == '-')) kp_buf_[kp_len_++] = '0';
        kp_buf_[kp_len_++] = '.'; kp_buf_[kp_len_] = 0; }
      break;
    case KY_SIGN:
      if (spec_.minv >= 0) { kp_msg_ = S_KP_ERR_NEG; break; }
      if (kp_len_ > 0 && kp_buf_[0] == '-') { memmove(kp_buf_, kp_buf_ + 1, (size_t)kp_len_); kp_len_--; }
      else if (kp_len_ < maxChars) { memmove(kp_buf_ + 1, kp_buf_, (size_t)kp_len_ + 1); kp_buf_[0] = '-'; kp_len_++; }
      break;
    case KY_BS: if (kp_len_ > 0) { kp_buf_[--kp_len_] = 0; } break;
    case KY_CLEAR: kp_len_ = 0; kp_buf_[0] = 0; break;
    case KY_CANCEL: if(keypad_direct_){closeModal();}else buildEditLayer(); return;      // back to the edit panel, value unchanged
    case KY_OK: {
      float v = 0; int msg = -1;
      // Main118: typing exactly the cmH2O text already shown keeps the stored value (an off-grid mm value is never rewritten by its rounded text)
      char shown[32]; editText(spec_, shown, sizeof(shown), edit_val_);
      if (spec_.cm && kp_len_ > 0 && !strcmp(kp_buf_, shown)) v = edit_val_;
      else if (!keypadParse(&v, &msg)) { kp_msg_ = msg; break; }
      closeModal();
      editCommit(v, -1);
      return;
    }
    default: break;
  }
  keypadRefresh();
}

// ---------------------------------------------------------------- keyboard (ASCII names)
static const char kLowerRows[3][11] = {"qwertyuiop", "asdfghjkl", "zxcvbnm"};
static char gKeyStr[2][128][2];    // [upper][ascii]
static bool gKeyInit = false;

static void initKeyStrings() {
  if (gKeyInit) return;
  for (int u = 0; u < 2; u++)
    for (int c = 0; c < 128; c++) {
      char ch = (char)c;
      if (u && ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
      gKeyStr[u][c][0] = ch; gKeyStr[u][c][1] = 0;
    }
  gKeyInit = true;
}

void Ui::openKeyboard(const char* initial) {
  initKeyStrings();
  closeToast();
  modal_ = M_KEYBOARD;
  kb_buf_[0] = 0; kb_len_ = 0; kb_msg_ = -1; kb_mode_ = KB_LOWER;
  if (initial) { strncpy(kb_buf_, initial, kNameMax); kb_buf_[kNameMax] = 0; kb_len_ = (int)strlen(kb_buf_); }
  openLayer(1, rcMake(0, 0, kScreenW, kScreenH), C_BG, C_BG, 0, true);
  int i = addW(1, K_CHIP, KY_DISPLAY, 4, 2, 250, 32, ST_CHIP, F_LEFT); setDyn(1, i, "", FONT_16B, 40);
  i = addW(1, K_LABEL, KY_COUNT, 258, 2, 58, 32, ST_LABEL2, F_RIGHT); setDyn(1, i, "", FONT_12, 12);
  const int pitch = 32, kh = 32;
  for (int c = 0; c < 10; c++) {                   // digits
    const char ch = (char)('0' + (c + 1) % 10);
    i = addW(1, K_BUTTON, (uint8_t)ch, 1 + c * pitch, 36, 30, kh, ST_BTN, 0);
    setPtr(1, i, gKeyStr[0][(int)ch], FONT_16B);
  }
  for (int r = 0; r < 3; r++) {
    const int n = (int)strlen(kLowerRows[r]);
    const int x0 = (r == 0) ? 1 : (r == 1 ? 17 : 49);
    for (int c = 0; c < n; c++) {
      const char ch = kLowerRows[r][c];
      i = addW(1, K_BUTTON, (uint8_t)ch, x0 + c * pitch, 70 + r * 34, 30, kh, ST_BTN, 0);
      setPtr(1, i, gKeyStr[0][(int)ch], FONT_16B);
    }
  }
  i = addW(1, K_BUTTON, KY_SHIFT, 1, 138, 46, kh, ST_BTN, 0); setStr(1, i, S_KB_SHIFT);
  i = addW(1, K_BUTTON, KY_BS, 273, 138, 46, kh, ST_BTN, 0); setStr(1, i, S_KB_BS);
  i = addW(1, K_BUTTON, '-', 1, 172, 40, kh, ST_BTN, 0); setPtr(1, i, gKeyStr[0]['-'], FONT_16B);
  i = addW(1, K_BUTTON, '_', 43, 172, 40, kh, ST_BTN, 0); setPtr(1, i, gKeyStr[0]['_'], FONT_16B);
  i = addW(1, K_BUTTON, KY_CLEAR, 85, 172, 44, kh, ST_BTN, 0); setStr(1, i, S_KB_CLEAR);
  i = addW(1, K_BUTTON, KY_CANCEL, 131, 172, stopVisible()?kStopX-139:92, kh, ST_BTN, 0); setStr(1, i, S_CANCEL);
  i = addW(1, K_BUTTON, KY_OK, 1, 206, stopVisible()?kStopX-8:222, kh, ST_PRIMARY, F_FX); setStr(1, i, S_KB_OK);
  keyboardRefresh();
}

void Ui::keyboardRefresh() {
  if (modal_ != M_KEYBOARD) return;
  const int d = findWidget(1, KY_DISPLAY);
  if (kb_msg_ >= 0) { setStr(1, d, kb_msg_); W(1, d).style = ST_CHIP_WARN; }
  else if (kb_len_ == 0) { setStr(1, d, S_KB_HINT); W(1, d).style = ST_CHIP; }
  else { char t[48]; fitInto(t, sizeof(t), kb_buf_, FONT_16B, 232, true); setDyn(1, d, t, FONT_16B, 40); W(1, d).style = ST_PLABEL; }
  char c[16];
  ufmt(c, sizeof(c), kStrText[S_KB_COUNT_FMT], kb_len_, kNameMax);
  setDyn(1, findWidget(1, KY_COUNT), c, FONT_12, 12);
  setFlag(1, findWidget(1, KY_SHIFT), F_ON, kb_mode_ == KB_UPPER);
  for (int r = 0; r < 3; r++)
    for (int k = 0; kLowerRows[r][k]; k++) {
      const int i = findWidget(1, kLowerRows[r][k]);
      if (i >= 0) W(1, i).text = gKeyStr[kb_mode_ == KB_UPPER ? 1 : 0][(int)kLowerRows[r][k]];
    }
}

void Ui::actKeyboard(int id) {
  kb_msg_ = -1;
  if ((id >= '0' && id <= '9') || (id >= 'a' && id <= 'z') || id == '-' || id == '_') {
    if (kb_len_ >= kNameMax) kb_msg_ = S_KB_ERR_LEN;
    else {
      char ch = (char)id;
      if (kb_mode_ == KB_UPPER && ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
      kb_buf_[kb_len_++] = ch; kb_buf_[kb_len_] = 0;
    }
  } else switch (id) {
    case KY_BS: if (kb_len_ > 0) kb_buf_[--kb_len_] = 0; break;
    case KY_CLEAR: kb_len_ = 0; kb_buf_[0] = 0; break;
    case KY_SHIFT: kb_mode_ = (kb_mode_ == KB_LOWER) ? KB_UPPER : KB_LOWER; break;
    case KY_CANCEL: if(name_action_){name_action_=0;closeModal();}else openSave(); return;
    case KY_OK:
      if (!validName(kb_buf_)) { kb_msg_ = S_KB_ERR_NAME; break; }
      if(name_action_){
        FileResult result=name_action_==1?be_.createFolder(list_dir_,kb_buf_):be_.newProgramName(list_dir_,kb_buf_);
        if(result!=FileResult::Ok){fileResultToast(result);break;}
        int action=name_action_;name_action_=0;strncpy(new_name_,kb_buf_,kNameMax);new_name_[kNameMax]=0;closeModal();
        if(action==1){listReload();return;}setup_start_=setup_end_=12;setup_dir_=1;setup_duration_=600;setup_delay_=0;gotoScreen(SC_SETUP,true);return;
      }
      strncpy(save_name_, kb_buf_, kNameMax); save_name_[kNameMax] = 0;
      save_msg_ = -1;
      openSave();
      return;
    default: break;
  }
  keyboardRefresh();
}

// ---------------------------------------------------------------- save dialog
void Ui::openSave() {
  modal_ = M_SAVE;
  const ProgramData* p = be_.program();
  if (save_name_[0] == 0 && p && p->meta.name[0] && validName(p->meta.name)) { strncpy(save_name_, p->meta.name, kNameMax); save_name_[kNameMax] = 0; }
  openLayer(1, kDlg, C_PANEL, C_LINE, 2, true);
  int i = addW(1, K_LABEL, SV_TITLE, 16, 40, 288, 22, ST_PLABEL, F_LEFT); setStr(1, i, S_SV_TITLE);
  i = addW(1, K_FIELD, SV_NAME, 16, 64, 288, 38, ST_FIELD, 0); setStr(1, i, S_SV_NAME); setDyn2(1, i, "", FONT_16B, 40);
  i = addW(1, K_LABEL, SV_FOLDER, 16, 106, 288, 22, ST_PLABEL2, F_LEFT); setDyn(1, i, "", FONT_14, 64);
  i = addW(1, K_BUTTON, SV_CANCEL, 16, 134, 136, 38, ST_BTN, 0); setStr(1, i, S_CANCEL);
  i = addW(1, K_BUTTON, SV_SAVE, 160, 134, 144, 38, ST_PRIMARY, F_FX); setStr(1, i, S_SAVE);
  saveRefresh();
}

void Ui::saveRefresh() {
  if (modal_ != M_SAVE) return;
  const int n = findWidget(1, SV_NAME);
  if (save_name_[0]) { char t[48]; fitInto(t, sizeof(t), save_name_, FONT_16B, 266); setDyn2(1, n, t, FONT_16B, 40); } else setStr2(1, n, S_SV_NAME_EMPTY);
  const int f = findWidget(1, SV_FOLDER);
  if (save_msg_ >= 0) { setStr(1, f, save_msg_); W(1, f).style = ST_PWARN; }
  else {
    char b[80];
    char dn[40];
    fitInto(dn, sizeof(dn), list_dir_[0] ? list_dir_ : kStrText[S_SV_ROOT], FONT_14, 170);
    ufmt(b, sizeof(b), kStrText[S_SV_FOLDER_FMT], dn);
    setDyn(1, f, b, FONT_14, 64);
    W(1, f).style = ST_PLABEL2;
  }
}

void Ui::doSave(bool overwrite) {
  if (running()) { save_msg_ = S_SET_BUSY; if (modal_ != M_SAVE) openSave(); else saveRefresh(); return; }
  // saveProgram owns the filename transaction; do not open a mutable curve edit
  // merely to rename it (or alter the working name when persistence refuses).
  char path[kPathMax + kNameMax + 4];
  if (list_dir_[0]) ufmt(path, sizeof(path), "%s/%s", list_dir_, save_name_); else ufmt(path, sizeof(path), "%s", save_name_);
  FileResult r = be_.saveProgram(path, overwrite);
  if (r == FileResult::Ok) {
    closeModal();
    toastStr(S_T_SAVED);
    strncpy(loaded_name_, save_name_, sizeof(loaded_name_) - 1); loaded_name_[sizeof(loaded_name_) - 1] = 0;
    strncpy(loaded_dir_, list_dir_, sizeof(loaded_dir_) - 1); loaded_dir_[sizeof(loaded_dir_) - 1] = 0;
    editor_fresh_ = false;
    save_name_[0] = 0;
    if (screen_ == SC_RECORD) { rec_mode_ = 0; rebuildScreen(); }
    return;
  }
  if (r == FileResult::Exists && !overwrite) {
    closeModal();
    openConfirm(CA_OVERWRITE, S_CF_OVERWRITE_TITLE, nullptr, S_CF_OVERWRITE_MSG, S_CF_OVERWRITE, S_CANCEL);
    return;
  }
  // inline error in the dialog
  switch (r) {
    case FileResult::NoSd: save_msg_ = S_FR_NOSD; break;
    case FileResult::BadName: save_msg_ = S_FR_BADNAME; break;
    case FileResult::Full: save_msg_ = S_FR_FULL; break;
    case FileResult::Busy: save_msg_ = S_FR_BUSY; break;
    case FileResult::Corrupt: save_msg_ = S_FR_CORRUPT; break;
    default: save_msg_ = S_FR_IO; break;
  }
  if (modal_ == M_SAVE) saveRefresh(); else { openSave(); }
}

void Ui::actSave(int id) {
  switch (id) {
    case SV_CANCEL: save_msg_ = -1; closeModal(); break;
    case SV_NAME: save_msg_ = -1; openKeyboard(save_name_); break;
    case SV_SAVE:
      if (save_name_[0] == 0) { save_msg_ = S_SV_NAME_FIRST; saveRefresh(); break; }
      if (!validName(save_name_)) { save_msg_ = S_KB_ERR_NAME; saveRefresh(); break; }
      save_msg_ = -1;
      doSave(false);
      break;
    default: break;
  }
}

// ---------------------------------------------------------------- fault dialog (layer 2)
void Ui::openFault() {
  openLayer(2, kDlg, C_PANEL, C_STOP, 2, true);
  int i = addW(2, K_LABEL, MD_TITLE, 16, 40, 288, 22, ST_PLABEL, F_LEFT); setStr(2, i, S_FLT_TITLE);
  i = addW(2, K_LABEL, MD_MSG, 16, 62, 288, 42, ST_PLABEL, F_LEFT | F_WRAP); setPtr(2, i, "", FONT_16);
  i = addW(2, K_LABEL, MD_MSG2, 16, 104, 288, 36, ST_PLABEL2, F_LEFT | F_WRAP); setStr(2, i, S_FLT_NOTE);
  i = addW(2, K_BUTTON, MD_NO, 16, 140, 136, 32, ST_BTN, 0); setStr(2, i, S_CLOSE);
  i = addW(2, K_BUTTON, MD_YES, 160, 140, 144, 32, ST_PRIMARY, F_FX); setStr(2, i, S_FLT_ACK);
  updateFault(be_.snapshot());
}

void Ui::updateFault(const Snapshot& s) {
  if (!L_[2].present) return;
  const char* t = be_.faultText(s.fault);
  setPtr(2, findWidget(2, MD_MSG), t ? t : "", FONT_16);
}

void Ui::actFault(int id) {
  if (id == MD_NO) { fault_dismissed_ = true; closeLayer(2); return; }
  if (id == MD_YES) {
    if (be_.ackFault()) { closeLayer(2); fault_dismissed_ = true; toastStr(S_T_ACKED); }
    else toastStr(S_T_ACK_FAIL);
  }
}

}  // namespace pc
