// ui_screens_form.cpp -- field-grid screens: knot editor, wave editor, recording editor, control params, limits, current cal
#include "pc_ui.h"
#include "ui_util.h"
#include "ui_ids.h"
#include "ui_parameters.h"
#include "ui_numfmt.h"
#include "pc_store.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

namespace pc {
using namespace ui;

int Ui::formKind() const {
  switch (screen_) {
    // R22J176: the published program decides the form on both editor screens (a publication can change its kind while the screen stays)
    case SC_KNOT: case SC_WAVE: { const ProgramData* p = be_.program(); if (!p) return screen_ == SC_WAVE ? FK_WAVE : FK_KNOT; return p->meta.source == 0 ? FK_REC : p->meta.source == 2 ? FK_WAVE : FK_KNOT; }
    case SC_CONTROL: return FK_CTRL;
    case SC_LIMITS: return FK_LIM;
    case SC_SETMENU: return FK_SET;   // R322
    default: return FK_LIM;
  }
}

static bool isProgramForm(int k) { return k == FK_KNOT || k == FK_WAVE || k == FK_REC; }
static const int kFormClock = 100;
// R22J174: the layout the CURRENT program needs on this screen; formRelayout() rebuilds (closing a dialog of the old layout, first page, no
// selection) when it is not the one buildForm built, so no update/act ever addresses a widget of the other layout (findWidget -1).
int Ui::formLayout() {
  const ProgramData* p = (screen_ == SC_KNOT || screen_ == SC_WAVE) ? be_.program() : nullptr;
  return (p && p->meta.source == 1) ? kFormClock : formKind();
}
bool Ui::formIsProgram() const { return isProgramForm(formKind()); }
// R22J176: a press in flight belongs to the layout it went down on: no later Up activates whatever now has that index. STOP's own press and a fresh Down are untouched.
void Ui::consumePress() {
  if (!t_active_ || t_consumed_) return;
  if (t_layer_ >= 0 && t_idx_ >= 0 && t_idx_ < L_[t_layer_].n) L_[t_layer_].w[t_idx_].flags &= (uint16_t)~F_PRESSED;
  holdCancel(); t_layer_ = -1; t_idx_ = -1; release_required_ = true; force_ = true;
}
// R22J176: also rebuilt when the program behind an unchanged layout was republished (even identical bytes and name): a dialog never outlives the view it was opened on.
bool Ui::formRelayout() {
  const bool stale = formLayout() != form_layout_ || (formIsProgram() && be_.programPublication() != form_pub_);
  if (!stale) return false;
  consumePress();
  if (modal_ != M_NONE) { modal_ = M_NONE; closeLayer(1); }
  keypad_direct_ = false; edit_bound_ = false;
  page_ = 0; sel_ = -1; rebuildScreen();
  return true;
}
// R22J176 (openEdit): the dialog is bound to the program view it reads. The token is taken with the view, the field spec is read after it, and the token is compared again, so
// a publication anywhere in this capture opens nothing. Non-program forms have no binding.
bool Ui::formBindEdit() {
  edit_bound_ = false;
  if ((screen_ != SC_KNOT && screen_ != SC_WAVE) || !formIsProgram()) return true;
  uint32_t token = 0;
  be_.programViewAt(&token);
  if (token == 0 || token != form_pub_ || formLayout() != form_layout_) { formRelayout(); return false; }
  edit_pub_ = token; edit_layout_ = form_layout_; edit_bound_ = true;
  return true;
}

int Ui::formCount() const {
  const int k = formKind();
  switch (k) {
    case FK_KNOT: { const ProgramData* p = be_.program(); return p ? 6 + (p->meta.knot_count > kMaxKnots ? kMaxKnots : p->meta.knot_count) : 0; }
    case FK_WAVE: return be_.program() ? 8 : 0;
    case FK_REC: return be_.program() ? 2 : 0;
    case FK_CTRL: return guiParameterVisibleCount();   // R22J172: the draft mode's visible fields
    case FK_LIM: return 1;
    case FK_SET: return menuRowCount();   // R322
    default: return 0;
  }
}

bool Ui::formEditable() const { return !running(); }
// R22J172: a field index is CANONICAL for the control form (visible in the draft mode), a list position for the other forms
bool Ui::formFieldOk(int i) const {
  if (formKind() == FK_CTRL) return guiParameterVisible(i);
  if (formKind() == FK_SET) return (guiParameterVisible(i) || i==19) && i!=27 && i!=29;   // R322
  return i >= 0 && i < formCount();
}

static void secText(char* out, int cap, uint32_t ds) { ufmt(out, (size_t)cap, "%lu.%lu", (unsigned long)(ds / 10), (unsigned long)(ds % 10)); }

void Ui::formLabel(int i, char* out, int cap) const {
  int k = formKind(); if (k == FK_SET) k = FK_CTRL;   // R322: menu code -> parameter / jam field
  if (cap > 0) out[0] = 0;
  if(screen_==SC_AUTOTUNE){ufmt(out,(size_t)cap,"%s",kStrText[S_MAN_TARGET]);return;}
  if(screen_==SC_SETUP){static const int text[5]={S_F_START_HOUR,S_F_DIR,S_SETUP_END,S_F_DURATION,S_F_DELAY};if(i>=0&&i<5)ufmt(out,(size_t)cap,"%s",kStrText[text[i]]);return;}
  if (!formFieldOk(i)) return;                   // stale index (the program/page changed under an open panel; R22J172: a hidden control field)
  int sid = -1;
  const ProgramData* p = be_.program();
  switch (k) {
    case FK_KNOT:
      if (i >= 6) {
        const int idx = i - 6;
        int hr = p ? knotHour(p->meta.start_hour, p->meta.dir, idx) : 12;
        ufmt(out, (size_t)cap, kStrText[S_F_KNOT_FMT], idx + 1, hr);
        return;
      }
      { static const int m[6] = {S_F_START_HOUR, S_F_DIR, S_F_TRAVEL, S_F_SMOOTH, S_F_DURATION, S_F_DELAY}; sid = m[i]; }
      break;
    case FK_WAVE: { static const int m[8] = {S_F_WAVE_LO, S_F_WAVE_HI, S_F_WAVE_START, S_F_WAVE_END, S_F_DIR, S_F_WAVE_SUP, S_F_DURATION, S_F_DELAY}; sid = m[i & 7]; break; }
    case FK_REC: sid = (i == 0) ? S_F_DURATION : S_F_DELAY; break;
    case FK_CTRL: ufmt(out,(size_t)cap,"%s",kGuiParameters[i].label);return;
    case FK_LIM: sid = S_LM_SCALE; break;
    default:return;
  }
  ufmt(out, (size_t)cap, "%s", kStrText[sid]);
}

void Ui::formValue(int i, char* out, int cap) const {
  int k = formKind(); if (k == FK_SET) k = FK_CTRL;   // R322: menu code -> parameter / jam field
  if (cap > 0) out[0] = 0;
  if (i < 0 || (screen_ != SC_MANUAL && !formFieldOk(i))) return;
  const ProgramData* p = be_.program();
  const Settings& st = be_.settings();
  char t[24];
  out[0] = 0;
  switch (k) {
    case FK_KNOT:
      if (!p) return;
      switch (i) {
        case 0: ufmt(out, (size_t)cap, kStrText[S_CLOCK_FMT], (int)p->meta.start_hour); break;
        case 1: ufmt(out, (size_t)cap, "%s", kStrText[p->meta.dir >= 0 ? S_V_CW : S_V_CCW]); break;
        case 2: ufmt(out, (size_t)cap, kStrText[S_V_DEG_FMT], (int)p->meta.travel_deg); break;
        case 3: ufmt(out, (size_t)cap, kStrText[S_V_PCT_FMT], (int)(safeClamp(p->meta.smooth_pct, 0, 100) + 0.5f)); break;
        case 4: secText(t, sizeof(t), p->meta.duration_ds); ufmt(out, (size_t)cap, kStrText[S_V_SEC_FMT], t); break;
        case 5: secText(t, sizeof(t), p->meta.delay_ds); ufmt(out, (size_t)cap, kStrText[S_V_SEC_FMT], t); break;
        default: fmtCm(out, cap, p->meta.knots[i - 6], 0); break;
      }
      break;
    case FK_WAVE:
      if (!p) return;
      switch (i) {
        case 0: fmtCm(out, cap, p->meta.wave_lo, 0); break;
        case 1: fmtCm(out, cap, p->meta.wave_hi, 0); break;
        case 2: fmtFixed(t, sizeof(t), p->meta.wave_start_clock, 1); ufmt(out, (size_t)cap, kStrText[S_V_CLOCK_FMT], t); break;
        case 3: fmtFixed(t, sizeof(t), p->meta.wave_end_clock, 1); ufmt(out, (size_t)cap, kStrText[S_V_CLOCK_FMT], t); break;
        case 4: ufmt(out, (size_t)cap, "%s", kStrText[p->meta.wave_dir >= 0 ? S_V_CW : S_V_CCW]); break;
        case 5: ufmt(out, (size_t)cap, kStrText[S_V_PCT_FMT], (int)lroundf(safeClamp(p->meta.wave_support, -0.5f, 0.5f) * 100.0f)); break;
        case 6: secText(t, sizeof(t), p->meta.duration_ds); ufmt(out, (size_t)cap, kStrText[S_V_SEC_FMT], t); break;
        default: secText(t, sizeof(t), p->meta.delay_ds); ufmt(out, (size_t)cap, kStrText[S_V_SEC_FMT], t); break;
      }
      break;
    case FK_REC:
      if (!p) return;
      secText(t, sizeof(t), i == 0 ? p->meta.duration_ds : p->meta.delay_ds);
      ufmt(out, (size_t)cap, kStrText[S_V_SEC_FMT], t);
      break;
    case FK_CTRL:
      { const GuiParameter& g=kGuiParameters[i]; const float gv=guiParameterValue(parameter_draft_,i);
        if(g.lo==0&&g.hi==1&&g.decimals==0&&g.step[0]==1)ufmt(out,(size_t)cap,"%s",kStrText[gv!=0?S_JM_V_ON:S_JM_V_OFF]);
        else if(guiParameterIsPressure(i))fmtCm(out,cap,gv,g.decimals);   // Main118: pressure fields shown in cmH2O
        else fmtNum(out,cap,gv,g.decimals); }   // R322: 9-significant fixed decimal for coefficient fields (ui_numfmt.h)
      break;
    case FK_LIM:
      fmtCm(out, cap, st.target_max_mmh2o, 0);
      break;
    default:break;
  }
}

static void numSpec(EditSpec* sp, float lo, float hi, int dec, int ns, float s0, float s1, float s2, int unit, float quant) {
  memset(sp, 0, sizeof(*sp));
  sp->kind = 0; sp->decimals = (uint8_t)dec; sp->nsteps = (uint8_t)ns;
  sp->minv = lo; sp->maxv = hi; sp->step[0] = s0; sp->step[1] = s1; sp->step[2] = s2;
  sp->unit = (uint16_t)unit; sp->quant = quant;
  sp->cm = unit == S_U_PRESS ? 1 : 0;   // Main118: every pressure numSpec is a cmH2O-text field
}
static void choiceSpec(EditSpec* sp, int a, int b) {
  memset(sp, 0, sizeof(*sp));
  sp->kind = 1; sp->nopt = 2; sp->opt[0] = (uint16_t)a; sp->opt[1] = (uint16_t)b; sp->unit = kNoStr;
}

bool Ui::formSpec(int i, EditSpec* sp, float* cur) const {
  if (screen_ == SC_MANUAL) {
    numSpec(sp, 0, be_.settings().target_max_mmh2o, 1, 3, 1, 10, 100, S_U_PRESS, 0);
    *cur = manual_target_;
    return true;
  }
  if(screen_==SC_AUTOTUNE){numSpec(sp,0,be_.settings().target_max_mmh2o,0,3,1,25,100,S_U_PRESS,1);*cur=tune_target_;return i==0;}
  if(screen_==SC_SETUP){
    if(i==0||i==2){numSpec(sp,1,12,0,1,1,0,0,S_U_CLOCK,1);*cur=(float)(i==0?setup_start_:setup_end_);}
    else if(i==1){choiceSpec(sp,S_V_CW,S_V_CCW);*cur=setup_dir_>0?0.0f:1.0f;}
    else if(i==3){numSpec(sp,0.1f,600,1,3,0.1f,1,10,S_U_SEC,0);*cur=setup_duration_/10.0f;}
    else if(i==4){numSpec(sp,0,60,1,3,0.1f,1,10,S_U_SEC,0);*cur=setup_delay_/10.0f;}
    else return false;
    return true;
  }
  if (!formFieldOk(i)) return false;            // R22J172: never a field hidden in the draft mode
  int k = formKind(); if (k == FK_SET) k = FK_CTRL;   // R322: menu code -> parameter / jam field
  const ProgramData* p = be_.program();
  const Settings& st = be_.settings();
  const float tmax = st.target_max_mmh2o;
  switch (k) {
    case FK_KNOT:
      if (!p) return false;
      switch (i) {
        case 0: numSpec(sp, 1, 12, 0, 1, 1, 0, 0, S_U_CLOCK, 1); *cur = p->meta.start_hour; return true;
        case 1: choiceSpec(sp, S_V_CW, S_V_CCW); *cur = p->meta.dir >= 0 ? 0.0f : 1.0f; return true;
        case 2: numSpec(sp, 360, 690, 0, 1, 30, 0, 0, S_U_DEG, 30); *cur = p->meta.travel_deg; return true;
        case 3: numSpec(sp, 0, 100, 0, 3, 1, 5, 10, S_U_PCT, 0); *cur = p->meta.smooth_pct; return true;
        case 4: numSpec(sp, 0.1f, 600, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.duration_ds / 10.0f; return true;
        case 5: numSpec(sp, 0, 60, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.delay_ds / 10.0f; return true;
        default: numSpec(sp, 0, tmax, 0, 3, 1, 10, 100, S_U_PRESS, 0); *cur = p->meta.knots[i - 6]; return true;
      }
    case FK_WAVE:
      if (!p) return false;
      switch (i) {
        case 0: numSpec(sp, 0, tmax, 0, 3, 1, 10, 100, S_U_PRESS, 0); *cur = p->meta.wave_lo; return true;
        case 1: numSpec(sp, 0, tmax, 0, 3, 1, 10, 100, S_U_PRESS, 0); *cur = p->meta.wave_hi; return true;
        case 2: numSpec(sp, 0, 12, 1, 3, 0.1f, 0.5f, 1, S_U_CLOCK, 0); *cur = p->meta.wave_start_clock; return true;
        case 3: numSpec(sp, 0, 12, 1, 3, 0.1f, 0.5f, 1, S_U_CLOCK, 0); *cur = p->meta.wave_end_clock; return true;
        case 4: choiceSpec(sp, S_V_CW, S_V_CCW); *cur = p->meta.wave_dir >= 0 ? 0.0f : 1.0f; return true;
        case 5: numSpec(sp, -50, 50, 0, 3, 1, 5, 10, S_U_PCT, 0); *cur = p->meta.wave_support * 100.0f; return true;
        case 6: numSpec(sp, 0.1f, 600, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.duration_ds / 10.0f; return true;
        default: numSpec(sp, 0, 60, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.delay_ds / 10.0f; return true;
      }
    case FK_REC:
      if (!p) return false;
      if (i == 0) { numSpec(sp, 0.1f, 600, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.duration_ds / 10.0f; }
      else { numSpec(sp, 0, 60, 1, 3, 0.1f, 1, 10, S_U_SEC, 0); *cur = p->meta.delay_ds / 10.0f; }
      return true;
    case FK_CTRL: {
      if(i==27||i==29)return false; // acquired status uses the real calibration workflow
      const GuiParameter& f=kGuiParameters[i];
      *cur=guiParameterValue(parameter_draft_,i);
      if(f.lo==0&&f.hi==1&&f.decimals==0&&f.step[0]==1){choiceSpec(sp,S_JM_V_OFF,S_JM_V_ON);return true;}   // R322: on/off fields are a choice, not a 0..1 stepper
      numSpec(sp,f.lo,f.hi,f.decimals,3,f.step[0],f.step[1],f.step[2],kNoStr,f.decimals==0?1:0);
      if(guiParameterIsPressure(i))sp->cm=1;   // Main118: unit carried in the row label, text in cmH2O
      return true;
    }
    case FK_LIM:
      numSpec(sp, kPressureScaleMinMmH2O, kPressureCeilMmH2O, 0, 3, 1, 10, 100, S_U_PRESS, 0);
      *cur = st.target_max_mmh2o;
      return i == 0;
    default:return false;
  }
}

void Ui::settingsApply(const Settings& ns) {
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  SetResult r = be_.applySettings(ns);
  setResultToast(r);
}

void Ui::knotResize(ProgramData* p, int newTravel) {
  const int nn = knotCountForTravel(newTravel);
  if (nn == 0) return;
  const int on = p->meta.knot_count > kMaxKnots ? kMaxKnots : p->meta.knot_count;
  const float fill = on > 0 ? p->meta.knots[on - 1] : 0.0f;
  for (int i = 0; i < kMaxKnots; i++) {
    if (i >= on && i < nn) p->meta.knots[i] = fill;
    if (i >= nn) p->meta.knots[i] = 0.0f;
  }
  p->meta.travel_deg = (uint16_t)newTravel;
  p->meta.knot_count = (uint8_t)nn;
}

void Ui::formPreview() {
  const int k = formKind();
  bool ok = true;
  if (k != FK_REC) ok = be_.rebuildProgram();
  preview_ok_ = ok;
  const int gi = findWidget(0, FM_GRAPH);
  const ProgramData* view = be_.programViewAt(&form_pub_);   // R22J176: this editor's own commit is what it shows now; view and token taken together
  if (gi >= 0 && ok) {
    graphLoadProgram(view, k == FK_KNOT);
    if (k == FK_KNOT && sel_ >= 0) { const int f = page_ * 6 + sel_; g_.mk_sel = f >= 6 ? f - 6 : -1; }
  }
}

void Ui::formApply(int i, float v, int choice) {
  if(screen_==SC_AUTOTUNE){if(!running()&&i==0&&finiteVal(v)&&v>=0&&v<=be_.settings().target_max_mmh2o)tune_target_=v;return;}
  if(screen_==SC_SETUP){if(i==0)setup_start_=(int)v;else if(i==1)setup_dir_=choice==0?1:-1;else if(i==2)setup_end_=(int)v;else if(i==3)setup_duration_=(uint32_t)(v*10+0.5f);else if(i==4)setup_delay_=(uint32_t)(v*10+0.5f);return;}
  if (running()) { toastStr(S_LOCK_TOAST); return; }
  // R22J176: a program form's commit needs the binding of its dialog and the same layout (the backend repeats the token check when it takes the writer, below)
  if (formIsProgram() && (!edit_bound_ || formLayout() != edit_layout_ || be_.programPublication() != edit_pub_)) { edit_bound_ = false; formRelayout(); return; }
  if (!formFieldOk(i)) return;                   // R22J172: a modal opened for a field the draft mode no longer shows writes nothing
  // A backend update may change a field's meaning while its modal is open.
  // Revalidate against the current field before any narrowing conversion.
  EditSpec current; float oldValue = 0;
  if (!formSpec(i, &current, &oldValue)) return;
  if (current.kind == 0) {
    if (!finiteVal(v) || !finiteVal(current.minv) || !finiteVal(current.maxv) ||
        v < current.minv || v > current.maxv) return;
  } else if (choice < 0 || choice >= current.nopt) return;
  int k = formKind(); if (k == FK_SET) k = FK_CTRL;   // R322: menu code -> parameter / jam field
  if (isProgramForm(k)) {
    ProgramData* p = be_.editProgramChecked(edit_pub_);
    edit_bound_ = false;     // one commit per binding
    if (!p) { formRelayout(); return; }
    ProgramMeta& m = p->meta;
    auto toDs = [](float sec) -> uint32_t { return (uint32_t)(sec * 10.0f + 0.5f); };
    if (k == FK_KNOT) {
      switch (i) {
        case 0: m.start_hour = (uint8_t)(v + 0.5f); break;
        case 1: m.dir = choice == 0 ? 1 : -1; break;
        case 2: knotResize(p, (int)(v + 0.5f)); break;
        case 3: m.smooth_pct = v; break;
        case 4: m.duration_ds = toDs(v); break;
        case 5: m.delay_ds = toDs(v); break;
        default: m.knots[i - 6] = v; break;
      }
    } else if (k == FK_WAVE) {
      switch (i) {
        case 0: m.wave_lo = v; break;
        case 1: m.wave_hi = v; break;
        case 2: m.wave_start_clock = v; break;
        case 3: m.wave_end_clock = v; break;
        case 4: m.wave_dir = choice == 0 ? 1 : -1; break;
        case 5: m.wave_support = v / 100.0f; break;
        case 6: m.duration_ds = toDs(v); break;
        default: m.delay_ds = toDs(v); break;
      }
    } else {
      if (i == 0) m.duration_ds = toDs(v); else m.delay_ds = toDs(v);
    }
    be_.markEdited();
    formPreview();
    // knot count may have changed: keep the page valid
    const int pages = (formCount() + 5) / 6;
    if (page_ >= pages) page_ = pages > 0 ? pages - 1 : 0;
    return;
  }
  Settings ns = be_.settings();
  if(k==FK_CTRL){
    if(current.kind==1)v=(float)choice;   // R322 on/off choice
    if(current.quant>0&&v!=roundf(v))return;
    if(v!=oldValue&&guiParameterAssign(parameter_draft_,i,v))parameter_changed_=true;
    return;
  }

  if (k != FK_LIM) return;
  ns.target_max_mmh2o = ns.display_max_mmh2o = v;
  settingsApply(ns);
}

// ---------------------------------------------------------------- build / update / act
void Ui::buildForm() {
  form_layout_ = (int8_t)formLayout();
  form_pub_ = be_.programPublication();   // R22J176: taken BEFORE the view is read: a later publication makes the next pass rebuild, never the reverse
  if(form_layout_==kFormClock){buildClock();return;}
  const int k = formKind();
  int tsid = S_ED_KNOT_TITLE;
  switch (k) {
    case FK_WAVE: tsid = S_ED_WAVE_TITLE; break;
    case FK_REC: tsid = S_ED_REC_TITLE; break;
    case FK_CTRL: tsid = S_CT_TITLE; break;
    case FK_LIM: tsid = S_LM_TITLE; break;
    default: break;
  }
  addHeader(tsid, true, 136);

  if(k==FK_CTRL){
    parameter_draft_=be_.settings();parameter_generation_=parameter_draft_.generation;parameter_changed_=false;
    ctrl_shown_[0]=ctrl_shown_[1]=ctrl_shown_[2]=-1;   // R22J172: nothing is tappable before a tile shows its field
    int row=addW(0,K_LABEL,FM_BANNER,12,32,296,18,ST_LABEL2,F_LEFT);setDyn(0,row,"",FONT_12,64);
    for(int j=0;j<3;++j){row=addW(0,K_ROW,(uint8_t)(FM_TILE0+j),12,54+j*40,296,40,ST_FLAT_ROW,0);setDyn(0,row,"",FONT_14,40);setDyn2(0,row,"",FONT_16B,40);}
    row=addW(0,K_LABEL,FM_PAGE,240,4,68,24,ST_LABEL2,F_RIGHT);setDyn(0,row,"",FONT_12,16);
    row=addW(0,K_BUTTON,FM_PREV,8,kFooterY,60,kBtnH,ST_BTN,0);setStr(0,row,S_ED_PREV);
    row=addW(0,K_BUTTON,FM_NEXT,72,kFooterY,60,kBtnH,ST_BTN,0);setStr(0,row,S_ED_NEXT);
    row=addW(0,K_BUTTON,FM_SAVE,136,kFooterY,60,kBtnH,ST_PRIMARY,F_FX);setStr(0,row,S_ED_SAVE);
    return;
  }
  if(k==FK_LIM){
    int row=0;
    {row=addW(0,K_ROW,FM_TILE0,12,50,296,40,ST_FLAT_ROW,0);setDyn(0,row,"",FONT_14,40);setDyn2(0,row,"",FONT_16B,40);}
    row=addW(0,K_LABEL,FM_NOTE,12,178,296,48,ST_WARN,F_LEFT|F_WRAP);setStr(0,row,S_LM_NOTE);W(0,row).font=FONT_12;
    return;
  }
  int i = addW(0, K_CHIP, FM_PAGE, 176, 4, 56, 24, ST_CHIP, F_HIDDEN); setDyn(0, i, "", FONT_14, 12);
  i = addW(0, K_CHIP, FM_LOCK, 236, 4, 76, 24, ST_CHIP_WARN, F_HIDDEN); setStr(0, i, S_LOCK_CHIP);
  preview_ok_ = true;
  if (isProgramForm(k)) {
    i = addW(0, K_GRAPH, FM_GRAPH, 10, 34, 300, 58, ST_GRAPH, 0);
    graphInit(0, i, G_STATIC);
    graphLoadProgram(be_.program(), k == FK_KNOT);
    i = addW(0, K_LABEL, FM_MSG, 10, 34, 300, 58, ST_WARN, F_HIDDEN); setStr(0, i, S_ED_PREVIEW_BAD);
    if (k == FK_REC) { i = addW(0, K_LABEL, FM_NOTE, 8, 140, 304, 40, ST_LABEL2, F_LEFT | F_WRAP); setStr(0, i, S_ED_REC_NOTE); }
  }
  for (int t = 0; t < 6; t++) {
    i = addW(0, K_FIELD, (uint8_t)(FM_TILE0 + t), 8 + (t % 3) * 103, 96 + (t / 3) * 42, 98, 38, ST_FIELD, F_HIDDEN);
    setDyn(0, i, "", FONT_12, 24);
    setDyn2(0, i, "", FONT_16B, 24);
  }
  if (isProgramForm(k)) {
    i = addW(0, K_BUTTON, FM_PREV, 8, kFooterY, 64, kBtnH, ST_BTN, 0); setStr(0, i, S_ED_PREV);
    i = addW(0, K_BUTTON, FM_NEXT, 76, kFooterY, 64, kBtnH, ST_BTN, 0); setStr(0, i, S_ED_NEXT);
    i = addW(0, K_BUTTON, FM_SAVE, 144, kFooterY, 80, kBtnH, ST_PRIMARY, 0); setStr(0, i, S_ED_SAVE);
  } else {
    i = addW(0, K_BUTTON, FM_PREV, 8, kFooterY, 64, kBtnH, ST_BTN, 0); setStr(0, i, S_ED_PREV);
    i = addW(0, K_BUTTON, FM_NEXT, 76, kFooterY, 64, kBtnH, ST_BTN, 0); setStr(0, i, S_ED_NEXT);
  }
}

void Ui::updateForm(const Snapshot& s) {
  if(formRelayout())return;
  if(form_layout_==kFormClock){updateClock(s);return;}
  const int k = formKind();

  if(k==FK_CTRL){
    if(!parameter_changed_&&!running()&&be_.settings().generation!=parameter_generation_){parameter_draft_=be_.settings();parameter_generation_=parameter_draft_.generation;}
    // R22J172: the tiles show the draft mode's visible canonical fields (display ordinal page_*3+j); the page is clamped when the mode
    // (or anything else) shrinks the list, and each page's note follows the canonical fields it shows (unchanged for the full list)
    char label[48],value[40];const int pages=(formCount()+2)/3;
    if(page_>=pages)page_=pages-1;
    if(page_<0)page_=0;
    int banner=S_PARAM_NOTE;
    for(int j=0;j<3;++j){const int field=guiParameterAt(page_*3+j),row=findWidget(0,FM_TILE0+j);ctrl_shown_[j]=(int8_t)field;setFlag(0,row,F_HIDDEN,field<0);if(field<0)continue;
      if(banner==S_PARAM_NOTE)banner=field==0?S_PARAM_UNITS:field==7?S_PARAM_RESET:field==16?S_PARAM_DETACH:(field==30||field==31)?S_PARAM_I2C:field==33?S_PARAM_MODE:field==34?S_PARAM_MODE_SEL:field==36?S_PARAM_SPD_UNITS:field==39?S_PARAM_SPD_MODEL:field==42?S_PARAM_SPD_START:(field==45||field==46)?S_PARAM_SPD_LIMIT:S_PARAM_NOTE;
      formLabel(field,label,sizeof label);formValue(field,value,sizeof value);setDyn(0,row,label,FONT_14,40);setDyn2(0,row,value,FONT_16B,40);setLock(0,row,running());}
    ufmt(value,sizeof value,"%d/%d",page_+1,pages);setDyn(0,findWidget(0,FM_PAGE),value,FONT_12,16);
    setDyn(0,findWidget(0,FM_BANNER),running()?kStrText[S_PARAM_LOCK]:parameter_changed_?kStrText[S_PARAM_DIRTY]:page_==0?"최소: 방향 최대 / 적분: 정상 PID 출력":page_==1?"응답 배수는 다음 튜닝에 적용":kStrText[banner],FONT_12,64);
    setFlag(0,findWidget(0,FM_PREV),F_DISABLED,page_<=0);setFlag(0,findWidget(0,FM_NEXT),F_DISABLED,page_+1>=pages);setLock(0,findWidget(0,FM_SAVE),running());return;
  }
  if(k==FK_LIM){
    char label[40],value[40];
    const int row=findWidget(0,FM_TILE0);formLabel(0,label,sizeof(label));formValue(0,value,sizeof(value));
    setDyn(0,row,label,FONT_14,40);setDyn2(0,row,value,FONT_16B,40);setLock(0,row,running());
    return;
  }
  const int count = formCount();
  const int pages = count > 0 ? (count + 5) / 6 : 1;
  if (page_ >= pages) page_ = pages - 1;
  if (page_ < 0) page_ = 0;
  const bool lock = !formEditable();
  char lab[40], val[40];
  for (int t = 0; t < 6; t++) {
    const int i = findWidget(0, FM_TILE0 + t);
    const int f = page_ * 6 + t;
    const bool show = f < count;
    setFlag(0, i, F_HIDDEN, !show);
    if (!show) continue;
    formLabel(f, lab, sizeof(lab));
    formValue(f, val, sizeof(val));
    setDyn(0, i, lab, FONT_12, 24);
    setDyn2(0, i, val, FONT_16B, 24);
    setFlag(0, i, F_SEL, sel_ == t && modal_ == M_NONE);
    setFlag(0, i, F_EDIT, sel_ == t && modal_ == M_EDIT);
    setLock(0, i, lock);
  }
  int i = findWidget(0, FM_PAGE);
  ufmt(val, sizeof(val), kStrText[S_ED_PAGE], page_ + 1, pages);
  setDyn(0, i, val, FONT_14, 12);
  setFlag(0, i, F_HIDDEN, pages <= 1);
  setFlag(0, findWidget(0, FM_LOCK), F_HIDDEN, !lock);
  i = findWidget(0, FM_PREV); if (i >= 0) setFlag(0, i, F_DISABLED, page_ <= 0);
  i = findWidget(0, FM_NEXT); if (i >= 0) setFlag(0, i, F_DISABLED, page_ + 1 >= pages);
  if (isProgramForm(k)) {
    const int gi = findWidget(0, FM_GRAPH), mi = findWidget(0, FM_MSG);
    if (gi >= 0) setFlag(0, gi, F_HIDDEN, !preview_ok_);
    if (mi >= 0) setFlag(0, mi, F_HIDDEN, preview_ok_);
    i = findWidget(0, FM_SAVE); if (i >= 0) { setFlag(0, i, F_DISABLED, lock || !preview_ok_); setFlag(0, i, F_LOCKED, lock); }
    // highlight the selected knot on the preview
    if (k == FK_KNOT && g_.mode == G_STATIC) {
      const int f = sel_ >= 0 ? page_ * 6 + sel_ : -1;
      const int want = (f >= 6) ? f - 6 : -1;
      if (want != g_.mk_sel && gi >= 0) { g_.mk_sel = want; W(0, gi).sig = 0; }
    }
  }
}

void Ui::formSelectTile(int tile) {
  if (sel_ == tile) openEdit(page_ * 6 + tile);
  else {
    sel_ = tile;
    if (formKind() == FK_KNOT && g_.mode == G_STATIC) {
      const int f = page_ * 6 + tile;
      g_.mk_sel = f >= 6 ? f - 6 : -1;
      const int gi = findWidget(0, FM_GRAPH);
      if (gi >= 0) W(0, gi).sig = 0;
    }
  }
}

void Ui::actForm(int id) {
  if(formRelayout()&&id!=ID_BACK)return;   // a tap on the old layout is not applied to the new program; Back still leaves (on the new layout)
  if(form_layout_==kFormClock){actClock(id);return;}
  const int k = formKind();

  if(k==FK_CTRL){
    if(id==ID_BACK){if(be_.snapshot().state==RunState::Cal)be_.stop(StopReason::Back);goBack();return;}
    if(id==FM_PREV&&page_>0){--page_;return;}
    if(id==FM_NEXT&&(page_+1)*3<formCount()){++page_;return;}
    if(running()){toastStr(S_LOCK_TOAST);return;}
    if(id==FM_SAVE){
      if(be_.settings().generation!=parameter_generation_){toastStr(S_PARAM_STALE);return;}
      if(!parameter_changed_)return;
      SetResult result=be_.applySettings(parameter_draft_);
      // Feedback only: App already made the atomic decision. Do not rebase/retry.
      if(result==SetResult::Busy&&be_.settings().generation!=parameter_generation_)toastStr(S_PARAM_STALE);
      else setResultToast(result);
      if(result==SetResult::Ok){parameter_draft_=be_.settings();parameter_generation_=parameter_draft_.generation;parameter_changed_=false;}
      return;
    }
    if(id>=FM_TILE0&&id<FM_TILE0+3){const int f=ctrl_shown_[id-FM_TILE0];if(!formFieldOk(f))return;   // R22J172: the canonical field this tile shows
      if(f==27||f==29){if(parameter_changed_){toastStr(S_PARAM_ZERO_DIRTY);return;}
        if(f==29)gotoScreen(SC_CALPRESS,true);
        else openConfirm(CA_CURRENT_ZERO,S_CC_TITLE,nullptr,S_PARAM_CURRENT_CONFIRM,S_OK,S_CANCEL);
      }else openEdit(f);
    }
    return;
  }
  if(k==FK_LIM){
    if(id==ID_BACK){goBack();return;}
    if(id==FM_TILE0)openEdit(0);
    return;
  }
  const int count = formCount();
  const int pages = count > 0 ? (count + 5) / 6 : 1;
  switch (id) {
    case ID_BACK:
      if (isProgramForm(k)) {
        if (be_.programDirty()) { openConfirm(CA_DISCARD_BACK, S_CF_DISCARD_TITLE, nullptr, S_CF_DISCARD_MSG, S_DISCARD, S_CF_KEEP); break; }
        if (editor_fresh_) be_.discardProgram();
      }
      goBack();
      break;
    case FM_PREV: if (page_ > 0) { page_--; sel_ = -1; } break;
    case FM_NEXT: if (page_ + 1 < pages) { page_++; sel_ = -1; } break;
    case FM_SAVE: if (!preview_ok_) toastStr(S_T_PREVIEW_FAIL); else openSave(); break;
    default:
      if (id >= FM_TILE0 && id <= FM_TILE5) {
        const int t = id - FM_TILE0;
        if (page_ * 6 + t < count) formSelectTile(t);
      }
      break;
  }
}

}  // namespace pc
