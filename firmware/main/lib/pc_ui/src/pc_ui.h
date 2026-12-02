// pc_ui.h -- Korean touch GUI for the pressure controller (320x240 landscape, resistive touch).
// Pure logic + Renderer interface. NO GPIO / Arduino / panel references. C++11, fixed buffers, no heap.
//
// Threading: everything (onTouch/tick/begin) runs in ONE task (the UI task). Backend methods are called from here.
// Firmware loop:   for each touch sample -> ui.onTouch(ev);   every loop or >= 20 Hz -> ui.tick(millis());
// STOP (large red button, fixed at ui::kStop*) reacts on touch-DOWN and calls backend.stop(User) FIRST.
#pragma once
#include <stdint.h>
#include "pc_types.h"
#include "pc_raw_touch.h"
#include "pc_ui_backend.h"
#include "pc_profile.h"
#include "pc_renderer.h"
#include "pc_font.h"
#include "ui_theme.h"
#include "ui_strings.h"

namespace pc {

struct TouchEvent {
  enum Type : uint8_t { Down = 0, Move = 1, Up = 2, Raw = 3 };
  Type type;
  int16_t x, y;          // calibrated screen pixels (landscape, origin top-left)
  int16_t raw_x, raw_y;  // raw controller coordinates (only used by the touch-calibration screen)
  uint32_t t_ms;
  RawTouch raw;
  uint16_t raw_threshold = 240;
  uint32_t epoch = 0;
  bool epoch_valid = false; // producers crossing a queue MUST stamp at creation
  uint32_t emulation_id = 0; // zero for the unchanged physical input path
  uint32_t hold_until_ms = 0; // only emulated Down has a fixed admission-relative hold deadline
};

// Callbacks into the firmware. saveTouchCal receives the affine map  x = m0*rx + m1*ry + m2,  y = m3*rx + m4*ry + m5.
class UiHooks {
 public:
  virtual ~UiHooks() {}
  virtual void saveTouchCal(const float m[6]) = 0;
  virtual bool saveTouchCalChecked(const float m[6]) { saveTouchCal(m); return true; }
  virtual bool saveTouchRecord(const float m[6], uint16_t) { return saveTouchCalChecked(m); }
  virtual bool saveTouchRecordAt(const float m[6],uint16_t threshold,uint32_t) { return saveTouchRecord(m,threshold); }
};

namespace ui {

struct Rect {
  int16_t x, y, w, h;
};
inline bool rcContains(const Rect& r, int px, int py) { return px >= r.x && py >= r.y && px < r.x + r.w && py < r.y + r.h; }
inline bool rcOverlap(const Rect& a, const Rect& b) {
  return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}
inline Rect rcMake(int x, int y, int w, int h) { Rect r; r.x = (int16_t)x; r.y = (int16_t)y; r.w = (int16_t)w; r.h = (int16_t)h; return r; }
inline Rect stopRect() { return rcMake(kStopX, kStopY, kStopW, kStopH); }

enum Kind : uint8_t { K_LABEL = 0, K_BUTTON, K_CHIP, K_FIELD, K_ROW, K_BAR, K_GRAPH, K_NUMERAL, K_CROSS, K_FILL, K_SLIDER, K_CLOCK, K_DOT };
enum Flag : uint16_t {
  F_HIDDEN = 1, F_DISABLED = 2, F_SEL = 4, F_EDIT = 8, F_ON = 16, F_PRESSED = 32, F_HOLD = 64, F_FX = 128,
  F_DENSE = 256, F_WRAP = 512, F_LEFT = 1024, F_RIGHT = 2048, F_LOAD = 4096, F_STOP = 8192,
  F_LOCKED = 16384       // disabled because something is running (tap explains why)
};

struct Widget {
  Rect r;
  const char* text;    // primary text (label / button caption / field label)
  const char* text2;   // secondary text (field value)
  uint32_t sig;        // signature at last draw; 0 = stale
  int16_t val;         // bar permille / numeral cache index / hold progress permille
  int16_t drawn_val;
  char* dyn;           // pool buffer owned by this widget (dynamic text), may be null
  char* dyn2;
  uint8_t kind, id, font, font2, style, cap, cap2, pad;
  uint16_t flags;
};

inline bool interactive(const Widget& w) {
  return (w.kind == K_BUTTON || w.kind == K_FIELD || w.kind == K_ROW || w.kind == K_SLIDER || w.kind == K_CLOCK) && !(w.flags & F_HIDDEN);
}

// Main124h 프로그램 list geometry (ui_screens_b.cpp buildProgList; the swipe band in ui_core.cpp touchMove): three 32 px rows from y 88.
constexpr int kPlRows = 3, kPlRowY = 88, kPlRowH = 32;
enum ScreenId : uint8_t {
  SC_HOME = 0, SC_MENU, SC_MANUAL, SC_PROGLIST, SC_PROGDETAIL, SC_PROGRUN, SC_CREATE, SC_KNOT, SC_WAVE,
  SC_RECORD, SC_SETTINGS, SC_CALPRESS, SC_CALCUR, SC_CONTROL, SC_LIMITS, SC_PAIR, SC_TOUCHCAL, SC_INFO, SC_HELP,
  SC_SETUP, SC_INTERP, SC_VALVE /* retired (Main113 v3): no route builds it; the id is kept so screen numbering stays stable */, SC_RESERVED_ANTIJAM,
  // R322: functional settings menus (M1..M8 share SC_SETMENU), model status, read-only diagnostics, 연결 (Wi-Fi(OTA) / 리모컨) and
  // the current-reference acquisition work screen (the only place a current-zero Cal runs; STOP visible)
  SC_SETMENU, SC_MODEL, SC_DIAG, SC_CONNECT, SC_WIFI, SC_RPAIR, SC_CURZERO,
  SC_FWSLOT /* 설정 > 연결 > 펌웨어 버전: other app slot view and manual selection (settings family, no STOP) */,
  SC_SETADV /* Main118 설정 > 고급 설정 hub (settings family, no STOP) */, SC_COUNT
};

static const ScreenId SC_AUTOTUNE=SC_CALCUR;
// R322: ONE definition of the work screens that draw and honour STOP. Ui::stopVisible(), the physical input-task fast path
// (src/main.cpp) and the console touch-emulation context (published from stopVisible) all use it. Settings-family screens
// (hub, menus, model, diagnostics, 연결, editors/keypads over them) never draw STOP and keep the STOP rectangle free of widgets.
inline bool isStopScreen(int sc) {
  return sc == SC_MANUAL || sc == SC_PROGRUN || sc == SC_RECORD || sc == SC_AUTOTUNE || sc == SC_CALPRESS ||
         sc == SC_TOUCHCAL || sc == SC_VALVE || sc == SC_CURZERO;
}
// Physical fast-path STOP: every STOP screen except touch calibration, whose raw-coordinate points own that area (cancel path).
inline bool isStopFastPathScreen(int sc) { return isStopScreen(sc) && sc != SC_TOUCHCAL; }
inline bool isSettingsFamily(int sc) {
  return sc == SC_SETTINGS || sc == SC_SETMENU || sc == SC_MODEL || sc == SC_DIAG || sc == SC_CONNECT || sc == SC_WIFI ||
         sc == SC_RPAIR || sc == SC_CONTROL || sc == SC_LIMITS || sc == SC_INFO || sc == SC_HELP || sc == SC_FWSLOT || sc == SC_SETADV;
}
enum ModalId : uint8_t { M_NONE = 0, M_CONFIRM, M_EDIT, M_KEYPAD, M_KEYBOARD, M_SAVE, M_SECRET /* R322 Wi-Fi SSID/PSK */, M_COUNT };

// Confirm dialog actions
enum ConfirmAct : uint8_t {
  CA_NONE = 0, CA_OPEN_PROGRAM, CA_DELETE, CA_DISCARD_BACK, CA_DISCARD_NEW_KNOT, CA_DISCARD_NEW_WAVE, CA_DISCARD_LOAD,
  CA_DISCARD_RECORD, CA_DISCARD_AGAIN, CA_OVERWRITE, CA_UNPAIR, CA_ACK_NOMINAL, CA_RESET_SETTINGS, CA_DISCARD_STARTRECORD, CA_DISCARD_SETUP, CA_CURRENT_ZERO,
  CA_DISCARD_SETMENU /* R322 */, CA_NOMINAL_ON, CA_SPD_RESET, CA_RC_UNPAIR, CA_WIFI_CLEAR, CA_START_CURZERO, CA_SAVE_MENU,
  CA_SLOT_SWITCH, CA_SLOT_RETRY   /* 펌웨어 버전 (confirm322) */
};

// Edit-panel specification (numeric stepper or choice)
struct EditSpec {
  uint8_t kind;          // 0 numeric, 1 choice
  uint8_t decimals;      // numeric display decimals
  uint8_t nsteps;        // numeric: step buttons (1..3)
  uint8_t nopt;          // choice: options (2..3)
  uint16_t title;        // StrId
  uint16_t unit;         // StrId (0xFFFF none)
  uint16_t opt[3];       // StrId per option
  float minv, maxv;
  float step[3];
  float quant;           // >0: values must be multiples of quant (keypad rejects others)
  uint8_t cm;            // Main118: a pressure field -- value/bounds/steps stay mmH2O, every TEXT is cmH2O (ui_numfmt.h boundary)
};

enum KbMode : uint8_t { KB_LOWER = 0, KB_UPPER = 1 };
enum FormKind : uint8_t { FK_KNOT = 0, FK_WAVE, FK_REC, FK_CTRL, FK_LIM, FK_CUR, FK_SET };

// Text placement result (shared by drawing and by the geometry tests, so the tests measure what is drawn).
struct TextMetrics {
  int lines;
  int ink_x0, ink_y0, ink_x1, ink_y1;   // absolute screen px, x1/y1 exclusive
  bool any;
  Rect zone;                            // box the text must stay inside
  bool overflow_lines;                  // more lines than fit the zone / than the layout supports
};

}  // namespace ui

class Ui {
 public:
  Ui(UiBackend& be, Renderer& r, UiHooks* hooks = nullptr);

  void begin();                         // draws Home. No backend side effects (reads only).
  void onTouch(const TouchEvent& e);    // state changes only; drawing happens in tick(). STOP acts immediately.
  void tick(uint32_t now_ms);           // poll backend, update dynamic widgets, draw dirty regions only
  bool needsRedraw() const { return force_ || pending_; }
  // Preview/test baseline: same model/time, full paint through the real renderer.
  // No backend or controller request is issued by this hook.
  void redrawAllForTest() { force_=true; invalidate(ui::rcMake(0,0,320,240)); }
  int screenId() const { return (int)screen_; }

  // ---- introspection (tests, preview tool). Cheap, read-only. ----
  int modalId() const { return (int)modal_; }
  bool faultOpen() const { return L_[2].present; }
  bool stopVisible() const;             // GUI-task only: the STOP hitbox is live in the current screen/layer context.
  bool toastOpen() const { return L_[3].present; }
  int layerCount() const { return 4; }
  bool layerPresent(int li) const { return L_[li].present; }
  bool layerBlocks(int li) const { return L_[li].blocks; }
  ui::Rect layerArea(int li) const { return L_[li].area; }
  int widgetCount(int li) const { return L_[li].present ? L_[li].n : 0; }
  const ui::Widget& widget(int li, int i) const { return L_[li].w[i]; }
  const ui::Widget& stopWidget() const { return stop_; }
  int findWidget(int li, int id) const;      // index or -1
  uint32_t stateKey() const;                 // screen/modal/selection/page digest for reachability search
  bool physicalRawHeld() const { return raw_down_; }
  bool holdActive() const { return hold_idx_ >= 0 && !hold_fired_; }
  int holdProgressMs(uint32_t now) const { return hold_idx_ >= 0 ? (int)(now - hold_t0_) : 0; }
  const char* toastText() const { return L_[3].present ? L_[3].w[0].text : ""; }
  int formSelForTest() const { return sel_; }
  void debugOpenToast(const char* s) { toast(s); }
  uint32_t drawPasses() const { return passes_; }
  int touchCalStage() const { return tc_stage_; }
  int overflowCount() const { return overflow_; }
  // Measure text `which` (0 = text, 1 = text2) of widget i in layer li exactly as drawn.
  bool measure(int li, int i, int which, ui::TextMetrics* m) const;

 private:
  struct Layer {
    ui::Widget* w;
    int cap, n;
    ui::Rect area;
    bool present, blocks, fresh;
    uint16_t bg, border;
    uint8_t bw;
  };
  struct Placed {
    int n;
    int start[8], len[8], x[8], base[8];
    FontId f;
    ui::Rect zone;
    bool overflow;
  };
  bool placeText(const ui::Widget& w, int which, Placed* p) const;

  // ---------- framework (ui_core.cpp) ----------
  void layerClear(int li);
  int addW(int li, uint8_t kind, uint8_t id, int x, int y, int w, int h, uint8_t style, uint16_t flags);
  ui::Widget& W(int li, int i) { return L_[li].w[i]; }
  void setStr(int li, int i, int strId);                 // static text + font from the string table
  void setStr2(int li, int i, int strId);                // secondary text (value) from the table
  void setPtr(int li, int i, const char* s, FontId f);   // pointer must outlive the widget
  void setDyn(int li, int i, const char* s, FontId f, int cap);   // copy into pool buffer (allocates once)
  void setDyn2(int li, int i, const char* s, FontId f, int cap);
  void setFlag(int li, int i, uint16_t f, bool on);
  void setLock(int li, int i, bool locked);          // F_DISABLED + F_LOCKED ("running" lock with visible reason)
  char* poolAlloc(int li, int n);
  void openLayer(int li, ui::Rect area, uint16_t bg, uint16_t border, int bw, bool blocks);
  void closeLayer(int li);
  // R21: origin = the lowest layer whose pixels the change can affect (a widget of layer li hiding: li; default 3 = any
  // layer, e.g. a closed/replaced layer). Layers above origin never lost pixels to it and are not repainted for it.
  void invalidate(const ui::Rect& r, int origin = 3);
  bool covered(int li, const ui::Rect& r) const;
  void fillExcludeStop(const ui::Rect& r, uint16_t c);
  void fillR(const ui::Rect& r, uint16_t c);
  void drawAll();
  void drawLayer(int li, bool force);
  void drawWidget(int li, ui::Widget& w);
  void drawBox(int li, ui::Widget& w);
  void drawLabel(int li, ui::Widget& w);
  void drawBar(ui::Widget& w, bool partial);
  void drawNumeral(ui::Widget& w, bool force);
  void numeralGlyph(const ui::Rect& r, const ui::Style& st, int x, char oldc, char newc);
  int numeralWidth(const char* t) const;   // Main118: drawn numeral width (narrow '.')
  void drawCross(ui::Widget& w);
  void drawSlider(ui::Widget& w);
  void drawClock(ui::Widget& w);
  void dragValue(int x);
  void drawStop();
  uint32_t widgetSig(const ui::Widget& w) const;
  void gotoScreen(int sc, bool push);
  void goBack();
  void rebuildScreen();
  void toast(const char* s);
  void toastStr(int strId);
  void closeToast();
  const char* lockReason() const;
  bool running() const;
  void fmtInt(char* out, int cap, long v) const;
  void fmtFixed(char* out, int cap, float v, int dec) const;
  void fmtDs(char* out, int cap, uint32_t ds) const;
  void fitInto(char* out, int cap, const char* s, FontId f, int maxw, bool tail = false) const;   // copy, shortening with ".." to fit maxw px
  void addHeader(int titleStr, bool back, int titleW = 172);

  // ---------- touch (ui_core.cpp) ----------
  void touchDown(const TouchEvent& e);
  void touchMove(const TouchEvent& e);
  void touchUp(const TouchEvent& e);
  int hitTest(int li, int x, int y) const;
  void activate(int li, int idx);
  void holdFire();
  void holdCancel();
  void syncInputEpoch();
  void trackSnapshot(const Snapshot& s, uint32_t now);
  void startResultToast(StartResult r);
  void fileResultToast(FileResult r);
  void setResultToast(SetResult r);
  void applyResultToast(SetResult r, bool limited);   // R22J171: Tune Apply feedback (a saved LIMITED model says so)

  // ---------- graph (ui_graph.cpp) ----------
  enum GMode : uint8_t { G_NONE = 0, G_LIVE, G_PROG, G_STATIC };
  void graphInit(int li, int wi, uint8_t mode);
  void graphLoadProgram(const ProgramData* p, bool markers);
  void graphFullDraw();
  void graphLiveUpdate(uint32_t now);
  void graphProgUpdate(const Snapshot& s);
  void graphLiveBackfill(uint32_t now);
  void graphDrawCols(int c0, int n);
  int graphRow(int16_t q) const;
  bool graphVisible() const;
  struct GraphState {
    int li, wi;
    uint8_t mode;
    bool inited;
    int w, h, x, y;
    int ymax4;                 // y scale max * 4
    uint32_t last_slot;
    uint32_t live_now, live_phase;
    int endpoint;             // latest valid measurement, not the sweep cursor
    int head, last_col;
    int nmk, mk_sel;
    int16_t pq[304], tq[304];
    int8_t mk_idx[304];
    int16_t mk_q[24];
    bool vgrid;
    uint32_t run_generation;
    int dn, d0[3], d1[3];      // pending partial column redraws (inclusive ranges)
  };
  void graphMark(int c0, int c1);
  void graphFlushDirty();

  // ---------- screens (ui_screens*.cpp) ----------
  void buildHome(); void updateHome(const Snapshot& s); void actHome(int id);
  void buildMenu(); void updateMenu(const Snapshot& s); void actMenu(int id);
  void buildManual(); void updateManual(const Snapshot& s); void actManual(int id);
  void buildProgList(); void updateProgList(const Snapshot& s); void actProgList(int id);
  void buildProgDetail(); void updateProgDetail(const Snapshot& s); void actProgDetail(int id);
  void buildProgRun(); void updateProgRun(const Snapshot& s); void actProgRun(int id);
  void buildCreate(); void updateCreate(const Snapshot& s); void actCreate(int id);
  void buildForm(); void updateForm(const Snapshot& s); void actForm(int id);
  void buildRecord(); void updateRecord(const Snapshot& s); void actRecord(int id);
  void buildSettings(); void updateSettings(const Snapshot& s); void actSettings(int id);
  void buildCalPress(); void updateCalPress(const Snapshot& s); void actCalPress(int id);
  void buildPair(); void updatePair(const Snapshot& s); void actPair(int id);
  void buildTouchCal(); void updateTouchCal(const Snapshot& s); void actTouchCal(int id);
  void buildInfo(); void updateInfo(const Snapshot& s); void actInfo(int id);
  void buildSetup();void updateSetup(const Snapshot& s);void actSetup(int id);
  void buildClock();void updateClock(const Snapshot& s);void actClock(int id);
  void buildInterp();void updateInterp(const Snapshot& s);void actInterp(int id);
  void buildAutotune(); void updateAutotune(const Snapshot& s); void actAutotune(int id);
  void buildHelp(); void updateHelp(const Snapshot& s); void actHelp(int id);

  // list / program helpers
  void listReload();
  void listPath(char* out, int cap, const char* name) const;
  void openProgramPath(const char* name);
  void enterEditor(int sc, bool fresh);
  // form helpers (field grid shared by knot/wave/control/limits/current screens)
  int formCount() const;
  void formLabel(int i, char* out, int cap) const;
  void formValue(int i, char* out, int cap) const;
  bool formSpec(int i, ui::EditSpec* sp, float* cur) const;
  void formApply(int i, float v, int choice);
  void formSelectTile(int tile);
  bool formEditable() const;
  Settings parameter_draft_;
  uint32_t parameter_generation_ = 0;
  bool parameter_changed_ = false;
  // R22J172 control form: fields are CANONICAL kGuiParameters indices everywhere (edit_field_, formSpec/formApply/formLabel/formValue);
  // only the tiles use display ordinals of the draft mode's visible list. ctrl_shown_ = the canonical field each tile last displayed:
  // a tap opens exactly that field, and nothing if it is no longer visible in the draft mode.
  int8_t ctrl_shown_[3] = {-1, -1, -1};
  bool formFieldOk(int i) const;
  // R22J174: the editor layout buildForm built (kFormClock = clock editor, else formKind()). A program that changes kind or disappears under an
  // open SC_KNOT/SC_WAVE (another channel publishes a different program) is re-laid out before any update or tap uses the old layout.
  int8_t form_layout_ = -1;
  uint32_t form_pub_ = 0;      // R22J176: publication token of the program view this editor screen shows
  uint32_t edit_pub_ = 0;      // the token and layout an open program-form dialog was bound to at openEdit
  int8_t edit_layout_ = -1;
  bool edit_bound_ = false;
  bool formIsProgram() const;
  void consumePress();
  int formLayout();
  bool formRelayout();
  bool formBindEdit();
  void settingsApply(const Settings& ns);
  void knotResize(ProgramData* p, int newTravel);
  void formPreview();

  // ---------- modals (ui_modals.cpp) ----------
  void openConfirm(uint8_t act, int titleStr, const char* msg, int msgStr, int yesStr, int noStr);
  bool openEdit(int field);
  void buildEditLayer();
  int formKind() const;
  void openKeypad();
  void openKeyboard(const char* initial);
  void openSave();
  void closeModal();
  void actModal(int id);
  void actConfirm(int id);
  void actEdit(int id);
  void actKeypad(int id);
  void actKeyboard(int id);
  void actSave(int id);
  void editRefresh();
  void editCommit(float v, int choice);
  void keypadRefresh();
  void keyboardRefresh();
  void saveRefresh();
  void doSave(bool overwrite);
  void openFault();
  void actFault(int id);
  void updateFault(const Snapshot& s);
  bool keypadParse(float* out, int* msgStr) const;

  // ---------- touch-cal math (pc_touchcal.cpp) ----------
  void tcCollect(const TouchEvent& e, bool final_point);
  void rawInput(const TouchEvent& e);
  void enterTouchRecovery(bool from_boot=false);
  void tcSolve();

  // ---------- state ----------
  UiBackend& be_;
  Renderer& rd_;
  // R22J171: count of renderer writes (every fillRect/blit goes through fillR/blitR): drawLayer repaints an overlay above a partly
  // covered widget only when that widget actually wrote pixels in this pass
  uint32_t ink_ = 0;
  void blitR(int x, int y, int w, int h, const uint16_t* px) { ++ink_; rd_.blit(x, y, w, h, px); }
  UiHooks* hooks_;
  bool begun_;
  bool force_, pending_;
  uint32_t now_, next_ms_, passes_;
  uint8_t screen_, modal_;
  int last_built_screen_;     // same-screen layout transitions clear only the body, not the entire screen
  uint8_t nav_[10];
  int nav_n_;

  Layer L_[4];
  ui::Widget w0_[48], w1_[50], w2_[10], w3_[2]; // 50 = 2 displays + 10 digits + 32 symbols + 6 controls
  ui::Widget stop_;
  bool stop_painted_;
  ui::Rect stop_painted_rect_;
  char pool_[4][1280];
  int pool_n_[4];
  char toast_buf_[64];
  uint32_t toast_until_;
  uint16_t band_[4096];
  GraphState g_;
  char ncache_[4][10];
  uint16_t ncache_fg_[4];

  // touch
  bool t_active_, t_consumed_, t_inside_;
  uint32_t seen_epoch_ = 0, touch_epoch_ = 0;
  uint32_t touch_serial_ = 0;   // R22J142: the Program lifecycle serial at the latest accepted Down
  uint32_t remote_refusal_seen_ = 0;
  uint32_t touch_until_ = 0;
  bool touch_until_valid_ = false;
  bool release_required_ = false;
  // Main113 held valve jog: the backend operation this touch owns (0 = none), its widget, and the latest contact sample of this touch.
  // Renewed every GUI tick only while this same touch is held inside it, fresh, in the same epoch, with no overlay; anything else ends it.
  uint32_t vjog_id_ = 0, touch_last_ms_ = 0, valve_hide_id_ = 0;
  int vjog_idx_ = -1;
  void vjogStart(int idx);
  void vjogTick(uint32_t now);
  void vjogEnd(bool lost = false);
  int t_layer_, t_idx_;
  int16_t t_x_, t_y_;
  int hold_layer_, hold_idx_;
  uint32_t hold_t0_;
  bool hold_fired_;

  // snapshot tracking
  bool fault_dismissed_, fault_seen_;
  uint32_t last_slot_ui_;
  bool slot_new_;
  bool list_sd_;
  bool editor_fresh_;

  // generic screen state
  int page_, sel_;
  float manual_target_;
  bool manual_inited_;
#if PC_CORE_MINIMAL
  bool remote_permit_ = false, remote_target_ok_ = false;   // Core remote START permit (published through remoteView)
  float remote_shown_ = 0.0f;                                // the target published with it
  void remotePermitSync();
#endif
  bool previous_active_ui_=false;

  // program list
  char list_dir_[kPathMax];
  ProgramEntry list_[4];
  int list_n_, list_total_, list_err_;     // list_err_: 0 ok, 1 sd absent, 2 io error
  int list_sel_;
  char loaded_name_[kNameMax + 1];
  char loaded_dir_[kPathMax];
  char pending_name_[kNameMax + 1];

  // editor / forms
  bool preview_ok_;
  uint8_t rec_mode_;                       // 0 idle, 1 recording, 2 result

  // modal state
  uint8_t confirm_act_;
  ui::EditSpec spec_;
  float edit_val_;
  int edit_field_, edit_step_, edit_choice_;
  char kp_buf_[32];          // R322: float32 9-significant fixed-decimal entry (e.g. 0.000000999999997) + sign + NUL
  int kp_len_, kp_msg_;
  char kb_buf_[kNameMax + 2];
  int kb_len_, kb_msg_;
  uint8_t kb_mode_;
  char save_name_[kNameMax + 2];
  int save_msg_;

  // pairing / calibration
  // touch calibration
  int tc_stage_;
  int overflow_;
  ui::Rect inval_[6];
  uint8_t inval_origin_[6];
  int ninval_;
  // Main118 adaptive touch calibration -- fixed size, no heap. tc_stage_: 0 intro, -1 release check, 1 acquiring (a target shown),
  // 6 validated result (Save offered), 7 stopped / failed (existing screen), 8 paused (per-target timeout or repeated unstable presses;
  // every collected point and the candidate are kept). Fit slots 0..4 are the existing five targets, 5..11 extra targets; validation
  // targets are never fitted. A press is ONE aggregate (n, sums, raw min/max) -- no sample buffer.
  struct TcSlot { float rx, ry; uint8_t state; uint8_t presses; };   // state: 0 empty, 1 kept, 2 set aside for re-measure
  TcSlot tc_fit_[12];
  float tc_vx_[3], tc_vy_[3];         // the CURRENT validation round's press means (scored, then discarded)
  uint8_t tc_vn_ = 0;                 // validation presses this round
  uint8_t tc_phase_ = 0;              // 0 fit, 1 validation
  int8_t tc_target_ = 0;              // 0..11 fit slot, 100..102 validation slot
  uint8_t tc_rejects_ = 0;            // consecutive unstable presses on the shown target
  uint8_t tc_pause_why_ = 0;          // 1 per-target timeout, 2 repeated unstable presses
  bool tc_last_reject_ = false, tc_fit_ok_ = false;
  int8_t tc_last_remeasure_ = -1;
  uint32_t tc_fit_epoch_ = 0, tc_val_epoch_ = 0xFFFFFFFFu;   // validation reruns only after the fit changed
  uint16_t tc_excluded_ = 0, tc_unstable_ = 0, tc_val_fails_ = 0;
  int32_t tc_sx_ = 0, tc_sy_ = 0;
  uint16_t tc_cnt_ = 0, tc_minx_ = 0, tc_maxx_ = 0, tc_miny_ = 0, tc_maxy_ = 0;
  float tc_m_[6];
  float tc_rms_, tc_val_rms_ = 0, tc_val_max_ = 0;
  bool tc_ok_;
  // raw tap / 2 s hold on the stopped (7) screen, independent of any map: armed only after a release
  bool tc_tap_armed_ = false, tc_tap_down_ = false;
  uint32_t tc_tap_since_ = 0;
  uint8_t tc_tap_n_ = 0;
  void tcReset();
  void tcPress();
  void tcRefit();
  void tcNextTarget();
  void tcScoreValidation();
  void tcPause(uint8_t why);
  void tcTargetXY(int* x, int* y) const;
  bool tcAcquiring() const { return tc_stage_ == 1; }
  int tcKeptCount() const;
  void rawStopped(const RawTouch& raw, uint16_t threshold, uint32_t now);   // stopped (7) screen: raw tap = 다시, 2 s hold = 나가기
  int help_pages_;
  int help_topic_=-1,help_detail_=0;
  float tune_target_=200;
  RawRecovery raw_recovery_;
  uint32_t boot_window_=0,boot_held_=0,recovery_epoch_=0,point_since_=0;
  bool boot_seen_=false,boot_holding_=false,raw_down_=false,recovery_owned_=false,tc_boot_=false;
  uint32_t raw_hold_since_=0;
  TouchEvent raw_last_={};
  bool keypad_direct_=false,dragging_=false,setup_confirmed_=false;
  int down_x_=0,down_y_=0,drag_y_=0,scroll_offset_=0,clock_point_=0,name_action_=0,pending_route_=0;
  int setup_start_=12,setup_end_=12,setup_dir_=1;
  uint32_t setup_duration_=600,setup_delay_=0;
  char new_name_[kNameMax+1]={};

  // ---------- R322 settings menus / 연결 / secret keyboard (ui_settings322.cpp) ----------
 public:
  static const int kSsidMax = 32, kPskMin = 8, kPskMax = 63;
  int menuForTest() const { return menu_; }
  int menuPageForTest() const { return page_; }
  bool menuDirtyForTest() const { return parameter_changed_; }
  // Secret-buffer introspection for leak tests: lengths only, never contents.
  int secretLenForTest() const { return sec_kind_ == 2 ? psk_len_ : ssid_len_; }
  bool secretBuffersZeroForTest() const {
    unsigned char acc = 0;
    for (size_t i = 0; i < sizeof(ssid_buf_); i++) acc |= (unsigned char)ssid_buf_[i];
    for (size_t i = 0; i < sizeof(psk_buf_); i++) acc |= (unsigned char)psk_buf_[i];
    for (size_t i = 0; i < sizeof(sec_view_); i++) acc |= (unsigned char)sec_view_[i];
    return acc == 0 && ssid_len_ == 0 && psk_len_ == 0;
  }
 private:
  void buildSetMenu(); void updateSetMenu(const Snapshot& s); void actSetMenu(int id);
  void buildSetAdv(); void updateSetAdv(const Snapshot& s); void actSetAdv(int id);   // Main118 고급 설정 hub
  void hubOpen(int8_t menu, uint8_t screen, bool needs_stop);
  void buildModel(); void updateModel(const Snapshot& s); void actModel(int id);
  void buildDiag(); void updateDiag(const Snapshot& s); void actDiag(int id);
  void buildConnect(); void updateConnect(const Snapshot& s); void actConnect(int id);
  void buildWifi(); void updateWifi(const Snapshot& s); void actWifi(int id);
  void buildRpair(); void updateRpair(const Snapshot& s); void actRpair(int id);
  void buildCurZero(); void updateCurZero(const Snapshot& s); void actCurZero(int id);
  void buildFwSlot(); void updateFwSlot(const Snapshot& s); void actFwSlot(int id);   // 펌웨어 버전
  bool fwActionable(const Snapshot& s) const;
  int menuRowCount() const;                       // rows of the open functional menu (menu_)
  int menuRowAt(int ordinal) const;               // catalog row index of a menu ordinal, -1 beyond
  void menuRowValue(int row, char* out, int cap, FontId* f) const;
  void menuEnterDraft();
  bool menuDraftStale() const;
  void menuSave(bool approved = false);
  void menuWarn(char* out, int cap) const;        // cross-field warning line (never a refusal)
  void connRefresh();
  void connRequestUi(ConnCmd c, const char* text, size_t len);
  void openSecret(int kind);                      // 1 SSID (shown), 2 PSK (masked)
  void actSecret(int id);
  void secretRefresh();
  void secretWipe();
  uint8_t menu_ = 0;                              // Main118: 0..8 (kMenuTitle322)
  uint8_t menu_ret_page_ = 0;                     // page to reopen when coming back from a work/read-only screen
  uint32_t menu_edit_generation_ = 0;
  bool menu_keep_draft_ = false;                  // returning from a read-only page keeps an unsaved draft
  void confirm322(uint8_t act, int id);
  int modelPages() const;
  int modelSummary(char* why, int wcap, char* man, int mcap, int* evid) const;
  void diagLine(int page, int k, int* label, char* out, int cap) const;
  int8_t menu_shown_[3] = {-1, -1, -1};           // catalog row each tile last displayed
  ConnView conn_;
  uint32_t conn_seq_ = 0xFFFFFFFFu;
  int conn_msg_ = -1;                             // inline guidance/refusal line id (StrId) on 연결 screens, -1 none
  // 펌웨어 버전 confirmation binding: the scan, label and STOP epoch the open dialog was opened for
  char fw_label_[24] = {};
  uint32_t fw_seq_ = 0, fw_epoch_ = 0;
  // dedicated secret buffers (never the 24 B filename buffer); zeroised on every cancel/confirm/close
  char ssid_buf_[kSsidMax + 1] = {};
  char psk_buf_[kPskMax + 1] = {};
  int ssid_len_ = 0, psk_len_ = 0;
  uint8_t sec_kind_ = 0, sec_page_ = 0;
  int sec_msg_ = -1;
  char sec_view_[kPskMax + 1] = {};                  // what the display shows: SSID text or one '*' per PSK char

  friend struct UiInternals;
};

}  // namespace pc
