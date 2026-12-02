// ui_core.cpp -- Ui framework: layers, retained widgets with signature-diff redraw, touch dispatch, tick.
#include "pc_ui.h"
#include "pc_pair_accept.h"
#include "ui_util.h"
#include "ui_ids.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

namespace pc {
using namespace ui;

static const uint32_t kHidSig = 1;
static void copyUtf8(char* dst, int cap, const char* src);

// ---------------------------------------------------------------- small helpers
static uint32_t fnv(uint32_t h, const void* p, int n) {
  const uint8_t* b = (const uint8_t*)p;
  for (int i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
  return h;
}
static uint32_t fnvStr(uint32_t h, const char* s) {
  if (!s) return fnv(h, "", 1);
  while (*s) { h ^= (uint8_t)*s++; h *= 16777619u; }
  return h * 31u + 7u;
}

static bool inRound(int dx, int dy, int w, int h, int rad) {
  if (dx < 0 || dy < 0 || dx >= w || dy >= h) return false;
  if (rad <= 0) return true;
  int ex = 0, ey = 0;
  if (dx < rad) ex = rad - dx; else if (dx >= w - rad) ex = dx - (w - rad) + 1;
  if (dy < rad) ey = rad - dy; else if (dy >= h - rad) ey = dy - (h - rad) + 1;
  if (ex == 0 || ey == 0) return true;
  const int a = 2 * ex - 1, b = 2 * ey - 1;
  return a * a + b * b <= 4 * rad * rad;
}

static int wrapLines(FontId f, const char* s, int maxw, bool wrap, int* st, int* ln, int maxLines, bool* overflow) {
  int n = 0;
  *overflow = false;
  const char* p = s;
  while (*p) {
    const char* q = p;
    while (*q && *q != '\n') q++;
    if (!wrap || p == q) {
      if (n >= maxLines) { *overflow = true; break; }
      st[n] = (int)(p - s); ln[n] = (int)(q - p); n++;
    } else {
      const char* ls = p;
      const char* c = p;
      const char* lastSpace = nullptr;
      int w = 0;
      while (c < q) {
        const char* cn = c;
        const uint32_t cp = utf8Next(&cn);
        const int adv = fontGlyph(f, cp).adv;
        if (cp == ' ') lastSpace = c;
        if (w + adv > maxw && c > ls) {
          const char* brk;
          const char* next;
          if (lastSpace && lastSpace > ls && cp != ' ') { brk = lastSpace; next = lastSpace + 1; }
          else if (cp == ' ') { brk = c; next = cn; }
          else { brk = c; next = c; }
          if (n >= maxLines) { *overflow = true; return n; }
          st[n] = (int)(ls - s); ln[n] = (int)(brk - ls); n++;
          ls = next; c = next; w = 0; lastSpace = nullptr;
          continue;
        }
        w += adv;
        c = cn;
      }
      if (ls < q || n == 0) {
        if (n >= maxLines) { *overflow = true; return n; }
        st[n] = (int)(ls - s); ln[n] = (int)(q - ls); n++;
      }
    }
    if (*q == '\n') { p = q + 1; if (!*p) break; } else p = q;
  }
  return n;
}

// ---------------------------------------------------------------- construction
Ui::Ui(UiBackend& be, Renderer& r, UiHooks* hooks) : be_(be), rd_(r), hooks_(hooks) {
  begun_ = false; force_ = true; pending_ = true; now_ = 0; next_ms_ = 0; passes_ = 0;
  screen_ = SC_HOME; modal_ = M_NONE; last_built_screen_ = -1; memset(nav_, 0, sizeof(nav_)); nav_n_ = 0;
  memset(w0_, 0, sizeof(w0_)); memset(w1_, 0, sizeof(w1_)); memset(w2_, 0, sizeof(w2_)); memset(w3_, 0, sizeof(w3_));
  memset(&stop_, 0, sizeof(stop_));
  stop_painted_ = false; stop_painted_rect_ = stopRect();
  memset(pool_, 0, sizeof(pool_)); memset(pool_n_, 0, sizeof(pool_n_));
  memset(toast_buf_, 0, sizeof(toast_buf_)); toast_until_ = 0;
  memset(band_, 0, sizeof(band_));
  memset(&g_, 0, sizeof(g_));
  memset(ncache_, 1, sizeof(ncache_)); memset(ncache_fg_, 0, sizeof(ncache_fg_));
  Widget* arr[4] = {w0_, w1_, w2_, w3_};
  const int caps[4] = {48, 50, 10, 2};
  for (int i = 0; i < 4; i++) {
    L_[i].w = arr[i]; L_[i].cap = caps[i]; L_[i].n = 0;
    L_[i].area = rcMake(0, 0, kScreenW, kScreenH);
    L_[i].present = false; L_[i].blocks = true; L_[i].fresh = false;
    L_[i].bg = C_PANEL; L_[i].border = C_LINE; L_[i].bw = 2;
  }
  L_[0].bg = C_BG; L_[0].border = C_BG; L_[0].bw = 0;
  L_[3].blocks = false;
  t_active_ = t_consumed_ = t_inside_ = false; t_layer_ = -1; t_idx_ = -1; t_x_ = t_y_ = 0;
  hold_layer_ = -1; hold_idx_ = -1; hold_t0_ = 0; hold_fired_ = false;
  fault_dismissed_ = fault_seen_ = false; last_slot_ui_ = 0xFFFFFFFFu; slot_new_ = true; list_sd_ = false; editor_fresh_ = false;
  page_ = 0; sel_ = -1; manual_target_ = 0; manual_inited_ = false;
  memset(list_dir_, 0, sizeof(list_dir_)); for (int k = 0; k < 4; k++) list_[k] = ProgramEntry(); list_n_ = list_total_ = list_err_ = 0; list_sel_ = -1;
  memset(loaded_name_, 0, sizeof(loaded_name_)); memset(loaded_dir_, 0, sizeof(loaded_dir_));
  memset(pending_name_, 0, sizeof(pending_name_));
  preview_ok_ = true; rec_mode_ = 0;
  confirm_act_ = CA_NONE; memset(&spec_, 0, sizeof(spec_)); edit_val_ = 0; edit_field_ = 0; edit_step_ = 0; edit_choice_ = 0;
  memset(kp_buf_, 0, sizeof(kp_buf_)); kp_len_ = 0; kp_msg_ = -1;
  memset(kb_buf_, 0, sizeof(kb_buf_)); kb_len_ = 0; kb_msg_ = -1; kb_mode_ = KB_LOWER;
  memset(save_name_, 0, sizeof(save_name_)); save_msg_ = -1;
  tc_stage_ = 0; overflow_ = 0; ninval_ = 0; memset(inval_origin_, 3, sizeof inval_origin_);
  tcReset();
  memset(tc_m_, 0, sizeof(tc_m_)); tc_rms_ = 0; tc_ok_ = false; help_pages_ = 7;
  stop_.r = stopRect(); stop_.kind = K_BUTTON; stop_.id = 0; stop_.style = ST_STOP; stop_.flags = F_STOP;
  stop_.text = kStrText[S_STOP]; stop_.font = kStrFont[S_STOP];
}

// ---------------------------------------------------------------- formatting
void Ui::fmtInt(char* out, int cap, long v) const { ufmt(out, (size_t)cap, "%ld", v); }

void Ui::fmtFixed(char* out, int cap, float v, int dec) const {
  if (!(v == v) || v > 1e9f || v < -1e9f) { ufmt(out, (size_t)cap, "--"); return; }
  int64_t scale = 1;
  for (int i = 0; i < dec; i++) scale *= 10;
  const bool neg = v < 0;
  double a = neg ? -(double)v : (double)v;
  int64_t scaled = (int64_t)(a * (double)scale + 0.5);
  if (scaled == 0) { /* avoid "-0.0" */ }
  const int64_t ip = scaled / scale, fp = scaled % scale;
  const char* sign = (neg && scaled != 0) ? "-" : "";
  if (dec == 0) ufmt(out, (size_t)cap, "%s%lld", sign, (long long)ip);
  else if (dec == 1) ufmt(out, (size_t)cap, "%s%lld.%01lld", sign, (long long)ip, (long long)fp);
  else if (dec == 2) ufmt(out, (size_t)cap, "%s%lld.%02lld", sign, (long long)ip, (long long)fp);
  else ufmt(out, (size_t)cap, "%s%lld.%03lld", sign, (long long)ip, (long long)fp);
}

void Ui::fmtDs(char* out, int cap, uint32_t ds) const {
  ufmt(out, (size_t)cap, "%lu.%lu", (unsigned long)(ds / 10), (unsigned long)(ds % 10));
}

void Ui::fitInto(char* out, int cap, const char* s, FontId f, int maxw, bool tail) const {
  if (!s) s = "";
  char tmp[96];
  const int safeCap = cap < (int)sizeof(tmp) - 3 ? cap : (int)sizeof(tmp) - 3;
  copyUtf8(tmp, safeCap, s);
  int len = (int)strlen(tmp);
  if (fontWidth(f, tmp) <= maxw) { ufmt(out, (size_t)cap, "%s", tmp); return; }
  // shorten (UTF-8 aware) until text plus ".." fits; the head or the tail of the text is kept
  int start = 0;
  while (len > 0) {
    if (tail) { start++; while (tmp[start] && ((uint8_t)tmp[start] & 0xC0) == 0x80) start++; len = (int)strlen(tmp) - start; if (len <= 0) break; }
    else { len--; while (len > 0 && ((uint8_t)tmp[len] & 0xC0) == 0x80) len--; if (len <= 0) break; }
    char cand[96];
    if (tail) ufmt(cand, sizeof(cand), "..%s", tmp + start);
    else { memcpy(cand, tmp, (size_t)len); cand[len] = 0; strcat(cand, ".."); }
    if (fontWidth(f, cand) <= maxw) { ufmt(out, (size_t)cap, "%s", cand); return; }
  }
  out[0] = 0;
}

// ---------------------------------------------------------------- layers / widgets
void Ui::layerClear(int li) {
  Layer& L = L_[li];
  L.n = 0;
  memset(L.w, 0, sizeof(Widget) * (size_t)L.cap);
  if (li < 4) pool_n_[li] = 0;
}

char* Ui::poolAlloc(int li, int n) {
  if (pool_n_[li] + n > (int)sizeof(pool_[li])) { overflow_++; return pool_[li]; }
  char* p = pool_[li] + pool_n_[li];
  pool_n_[li] += n;
  p[0] = 0;
  return p;
}

int Ui::addW(int li, uint8_t kind, uint8_t id, int x, int y, int w, int h, uint8_t style, uint16_t flags) {
  Layer& L = L_[li];
  int i;
  if (L.n >= L.cap) { overflow_++; i = L.cap - 1; } else i = L.n++;
  Widget& wd = L.w[i];
  memset(&wd, 0, sizeof(wd));
  wd.r = rcMake(x, y, w, h);
  wd.kind = kind; wd.id = id; wd.style = style; wd.flags = flags;
  wd.font = FONT_14; wd.font2 = FONT_16B;
  return i;
}

void Ui::setStr(int li, int i, int sid) { Widget& w = W(li, i); w.text = kStrText[sid]; w.font = kStrFont[sid]; }
void Ui::setStr2(int li, int i, int sid) { Widget& w = W(li, i); w.text2 = kStrText[sid]; w.font2 = kStrFont[sid]; }
void Ui::setPtr(int li, int i, const char* s, FontId f) { Widget& w = W(li, i); w.text = s; w.font = f; }

static void copyUtf8(char* dst, int cap, const char* src) {
  if (cap <= 0) return;
  int n = 0;
  if (src) {
    const char* p = src;
    while (*p) {
      const char* q = p;
      const uint32_t cp = utf8Next(&q);
      if (cp == 0xFFFD) { p = q; continue; }    // truncated/backend malformed input: drop invalid bytes (never draw a half Hangul glyph)
      const int nb = (int)(q - p);
      if (n + nb >= cap) break;
      memcpy(dst + n, p, (size_t)nb);
      n += nb; p = q;
    }
  }
  dst[n] = 0;
}

void Ui::setDyn(int li, int i, const char* s, FontId f, int cap) {
  Widget& w = W(li, i);
  if (!w.dyn) { w.dyn = poolAlloc(li, cap); w.cap = (uint8_t)cap; }
  copyUtf8(w.dyn, w.cap, s);
  w.text = w.dyn;
  w.font = f;
}
void Ui::setDyn2(int li, int i, const char* s, FontId f, int cap) {
  Widget& w = W(li, i);
  if (!w.dyn2) { w.dyn2 = poolAlloc(li, cap); w.cap2 = (uint8_t)cap; }
  copyUtf8(w.dyn2, w.cap2, s);
  w.text2 = w.dyn2;
  w.font2 = f;
}
void Ui::setFlag(int li, int i, uint16_t f, bool on) {
  Widget& w = W(li, i);const bool wasHidden=(w.flags&F_HIDDEN)!=0;
  if (on) w.flags = (uint16_t)(w.flags | f); else w.flags = (uint16_t)(w.flags & ~f);
  if(wasHidden!=((w.flags&F_HIDDEN)!=0)){
    if(w.flags&F_HIDDEN)invalidate(w.r,li); // restore the actual visible owner, not a late blank over it (layers <= li only)
    w.sig=(w.flags&F_HIDDEN)?kHidSig:0;force_=true;
  }
}

void Ui::setLock(int li, int i, bool locked) {
  setFlag(li, i, F_DISABLED, locked);
  setFlag(li, i, F_LOCKED, locked);
}

int Ui::findWidget(int li, int id) const {
  for (int i = 0; i < L_[li].n; i++) if (L_[li].w[i].id == id && L_[li].w[i].kind != K_FILL) return i;
  return -1;
}

uint32_t Ui::stateKey() const {
  uint32_t k = screen_;
  k |= (uint32_t)modal_ << 5;
  k |= (uint32_t)(L_[2].present ? 1 : 0) << 8;
  k |= (uint32_t)((sel_ + 1) & 63) << 9;
  k |= (uint32_t)(page_ & 15) << 15;
  k |= (uint32_t)(rec_mode_ & 3) << 19;
  k |= (uint32_t)((tc_stage_ == 8 ? 2 : tc_stage_) & 7) << 21;   // Main118: stages 2..5 are unused, paused (8) takes 2
  k |= (uint32_t)(confirm_act_ & 15) << 24;
  k |= (uint32_t)((list_sel_ + 1) & 7) << 28;
  // The eight public menus share a screen and page counter, not a route.
  // rec/touch-cal state is irrelevant on a menu; retain its identity here.
  if(screen_==SC_SETMENU) k=(k&~(15u<<19))|((uint32_t)(menu_&15)<<19);
  // Empty and actionable name-entry states expose different public routes.
  // Preserve just availability, never name/SSID/secret contents in the digest.
  if(modal_==M_KEYBOARD || modal_==M_SECRET) {
    const int ok=findWidget(1,ui::KY_OK);
    if(ok>=0 && !(L_[1].w[ok].flags&F_DISABLED))k|=0x80000000u;
  }
  return k;
}

// ---------------------------------------------------------------- signatures
uint32_t Ui::widgetSig(const Widget& w) const {
  uint32_t h = 2166136261u;
  h = fnv(h, &w.kind, 1);
  h = fnv(h, &w.style, 1);
  h = fnv(h, &w.flags, 2);
  h = fnv(h, &w.r, (int)sizeof(Rect));
  if (w.kind == K_NUMERAL || w.kind == K_GRAPH) { /* custom incremental draw */ }
  else {
    h = fnv(h, &w.font, 1); h = fnv(h, &w.font2, 1);
    h = fnvStr(h, w.text); h = fnvStr(h, w.text2);
    if (w.kind != K_BAR && !(w.flags & F_HOLD)) h = fnv(h, &w.val, 2);
  }
  if (h < 2) h += 2;
  return h;
}

// ---------------------------------------------------------------- text placement
bool Ui::placeText(const Widget& w, int which, Placed* p) const {
  p->n = 0; p->overflow = false;
  const char* text = which ? w.text2 : w.text;
  const FontId f = (FontId)(which ? w.font2 : w.font);
  p->f = f;
  p->zone = w.r;
  if (!text || !*text) return false;
  Rect zone = w.r;
  int padx = 0;
  int align = 0;   // 0 center, 1 left, 2 right
  switch (w.kind) {
    case K_FIELD:
      padx = 8; align = w.style==ST_OPEN_FIELD?0:1;
      if (screen_ == SC_MANUAL && w.id == MA_TARGET) {   // Main113: one 32 px row, caption left | value right
        if (which == 0) { zone = rcMake(w.r.x, w.r.y, 72, w.r.h); align = 1; }
        else { zone = rcMake(w.r.x + 72, w.r.y, w.r.w - 72, w.r.h); align = 2; }
        break;
      }
      if (which == 0) zone = rcMake(w.r.x, w.r.y + 1, w.r.w, 15);
      else {zone = rcMake(w.r.x, w.r.y + 16, w.r.w, w.r.h - 17);if(screen_==SC_KNOT&&w.id==CK_VALUE){zone.w=76;align=2;}}
      break;
    case K_ROW:
      padx = 8; align = which ? 2 : 1;
      if(w.style==ST_FLAT_ROW){
        if(w.text2&&*w.text2)zone=which?rcMake(w.r.x+w.r.w/2,w.r.y,w.r.w/2-(screen_==SC_AUTOTUNE&&w.id==AT_TARGET?74:(screen_==SC_SETMENU?0:18)),w.r.h):rcMake(w.r.x,w.r.y,w.r.w/2,w.r.h);
        else zone.w-=18;
      }else if(w.style==ST_BROWSER){zone.x+=24;zone.w-=42;}
      break;
    case K_BUTTON: case K_CHIP:
      padx = 4;
      if (w.flags & F_LEFT) { align = 1; padx = 8; } else if (w.flags & F_RIGHT) { align = 2; padx = 8; }
      break;
    default:
      padx = 0;
      if (w.flags & F_LEFT) align = 1; else if (w.flags & F_RIGHT) align = 2;
      break;
  }
  p->zone = zone;
  const int innerW = zone.w - 2 * padx;
  bool ov = false;
  p->n = wrapLines(f, text, innerW, (w.flags & F_WRAP) != 0, p->start, p->len, 8, &ov);
  p->overflow = ov;
  const int fs = fontSize(f);
  const int lh = fs + (fs * 3 + 5) / 10;
  int fit = zone.h / lh;
  if (fit < 1) fit = 1;
  if (p->n > fit) { p->n = fit; p->overflow = true; }       // never draw outside the zone
  const int total = p->n * lh;
  const int ytop = zone.y + (zone.h - total) / 2 - ((w.flags & F_HOLD) ? 3 : 0);
  for (int i = 0; i < p->n; i++) {
    const int lw = fontWidth(f, text + p->start[i], p->len[i]);
    int x;
    if (align == 1) x = zone.x + padx;
    else if (align == 2) x = zone.x + zone.w - padx - lw;
    else x = zone.x + (zone.w - lw) / 2;
    p->x[i] = x;
    p->base[i] = ytop + i * lh + lh / 2 + fontCenterOff(f);
  }
  return p->n > 0;
}

namespace {
struct NumGeo { int A, D, dpen; };
NumGeo numGeo() {
  const Glyph g0 = fontGlyph(FONT_D40, '0');
  NumGeo n; n.A = g0.adv > 0 ? g0.adv : 20; n.D = n.A; n.dpen = 0;
  const Glyph d = fontGlyph(FONT_D40, '.');
  if (d.found && d.w > 0) {
    const int side = g0.xoff > 1 ? g0.xoff : 1;
    const int D = d.w + 2 * side;
    if (D < n.A) { n.D = D; n.dpen = side - d.xoff; }
  }
  return n;
}
inline int numAdv(const NumGeo& n, char c) { return c == '.' ? n.D : n.A; }
inline int numPen(const NumGeo& n, char c) { return c == '.' ? n.dpen : 0; }
inline bool numInked(char c) { return c != ' ' && c != 0 && c != 1; }
int numSlots(const NumGeo& n, int rw) { if (rw < n.D) return 0; int s = (rw - n.D) / n.A + 1; return s > 9 ? 9 : s; }
void numPos(const NumGeo& n, const char* c, int slots, bool left, int rw, int* x) {
  if (left) { int p = 0; for (int s = 0; s < slots; s++) { x[s] = p; p += numAdv(n, c[s]); } }
  else { int p = rw; for (int s = slots - 1; s >= 0; s--) { p -= numAdv(n, c[s]); x[s] = p; } }
}
}  // namespace

bool Ui::measure(int li, int i, int which, TextMetrics* m) const {
  const Widget& w = L_[li].w[i];
  Placed p;
  m->lines = 0; m->any = false; m->ink_x0 = m->ink_y0 = m->ink_x1 = m->ink_y1 = 0; m->overflow_lines = false; m->zone = w.r;
  if (w.kind == K_NUMERAL) {   // Main118: the drawn slot layout (narrow '.'), not the tabular table advance
    const char* t = which ? w.text2 : w.text;
    if (!t || !*t) return false;
    const NumGeo n = numGeo(); const int slots = numSlots(n, w.r.w); const int tl = (int)strlen(t); const bool left = (w.flags & F_LEFT) != 0;
    char c[10]; int x[10];
    for (int s = 0; s < slots; s++) { const int ti = left ? s : tl - (slots - s); c[s] = (ti >= 0 && ti < tl) ? t[ti] : ' '; }
    numPos(n, c, slots, left, w.r.w, x);
    const int base = w.r.y + w.r.h / 2 + fontCenterOff(FONT_D40);
    m->lines = 1; m->overflow_lines = tl > slots;
    for (int s = 0; s < slots; s++) {
      if (!numInked(c[s])) continue;
      const Glyph g = fontGlyph(FONT_D40, (uint8_t)c[s]); if (!g.w || !g.h) continue;
      const int x0 = w.r.x + x[s] + numPen(n, c[s]) + g.xoff, x1 = x0 + g.w, y0 = base + g.yoff, y1 = y0 + g.h;
      if (!m->any) { m->ink_x0 = x0; m->ink_y0 = y0; m->ink_x1 = x1; m->ink_y1 = y1; m->any = true; }
      else { if (x0 < m->ink_x0) m->ink_x0 = x0; if (y0 < m->ink_y0) m->ink_y0 = y0; if (x1 > m->ink_x1) m->ink_x1 = x1; if (y1 > m->ink_y1) m->ink_y1 = y1; }
    }
    return true;
  }
  if (!placeText(w, which, &p)) return false;
  const char* text = which ? w.text2 : w.text;
  m->lines = p.n; m->zone = p.zone; m->overflow_lines = p.overflow;
  for (int k = 0; k < p.n; k++) {
    InkBox b = fontInk(p.f, text + p.start[k], p.len[k]);
    if (!b.any) continue;
    const int x0 = p.x[k] + b.x0, y0 = p.base[k] + b.y0, x1 = p.x[k] + b.x1, y1 = p.base[k] + b.y1;
    if (!m->any) { m->ink_x0 = x0; m->ink_y0 = y0; m->ink_x1 = x1; m->ink_y1 = y1; m->any = true; }
    else {
      if (x0 < m->ink_x0) m->ink_x0 = x0;
      if (y0 < m->ink_y0) m->ink_y0 = y0;
      if (x1 > m->ink_x1) m->ink_x1 = x1;
      if (y1 > m->ink_y1) m->ink_y1 = y1;
    }
  }
  return true;
}

// ---------------------------------------------------------------- drawing primitives
void Ui::fillR(const Rect& r, uint16_t c) {
  if (r.w <= 0 || r.h <= 0) return;
  ++ink_;
  rd_.fillRect(r.x, r.y, r.w, r.h, c);
}

void Ui::fillExcludeStop(const Rect& r, uint16_t c) {
  if(!stopVisible()){fillR(r,c);return;}
  const Rect s = stopRect();
  if (!rcOverlap(r, s)) { fillR(r, c); return; }
  const int rx1 = r.x + r.w, ry1 = r.y + r.h, sx1 = s.x + s.w, sy1 = s.y + s.h;
  if (r.y < s.y) fillR(rcMake(r.x, r.y, r.w, s.y - r.y), c);                    // above
  if (ry1 > sy1) fillR(rcMake(r.x, sy1, r.w, ry1 - sy1), c);                    // below
  const int y0 = r.y > s.y ? r.y : s.y, y1 = ry1 < sy1 ? ry1 : sy1;
  if (r.x < s.x) fillR(rcMake(r.x, y0, s.x - r.x, y1 - y0), c);                 // left
  if (rx1 > sx1) fillR(rcMake(sx1, y0, rx1 - sx1, y1 - y0), c);                 // right
}

bool Ui::covered(int li, const Rect& r) const {
  for (int j = li + 1; j < 4; j++) if (L_[j].present && rcOverlap(L_[j].area, r)) return true;
  return false;
}

void Ui::invalidate(const Rect& r, int origin) {
  if (ninval_ >= 6) { ninval_ = 1; inval_[0] = rcMake(0, 0, kScreenW, kScreenH); inval_origin_[0] = 3; return; }
  inval_origin_[ninval_] = (uint8_t)(origin < 0 ? 0 : (origin > 3 ? 3 : origin));
  inval_[ninval_++] = r;
  force_ = true;
}

void Ui::openLayer(int li, Rect area, uint16_t bg, uint16_t border, int bw, bool blocks) {
  Layer& L = L_[li];
  // Replacement relinquishes the old paint footprint before taking the new
  // one. A smaller dialog must not strand ink from a full-screen keyboard.
  // Keep normal covered-widget deferral; invalidate owns restoration below it.
  if (L.present) invalidate(L.area);
  L.present = true; L.area = area; L.bg = bg; L.border = border; L.bw = (uint8_t)bw; L.blocks = blocks; L.fresh = true;
  layerClear(li);
  force_ = true;
}

void Ui::closeLayer(int li) {
  Layer& L = L_[li];
  if (!L.present) return;
  L.present = false; L.n = 0;
  invalidate(L.area);
}

// ---------------------------------------------------------------- widget drawing
void Ui::drawLabel(int li, Widget& w) {
  const Style st = kStyles[w.style];
  uint16_t fg = st.fg;
  if (w.flags & F_DISABLED) fg = C_DIS_FG;
  Placed p0, p1;
  placeText(w, 0, &p0);
  const bool has2 = placeText(w, 1, &p1);
  Rect r = w.r;
  // These constant inline units move with the numeral. Their prior ink is
  // invalidated by the producer; empty layout margins own no painted pixels.
  if(w.kind==K_LABEL&&w.font==FONT_12&&w.text==kStrText[S_UNIT_CMH2O12]&&!has2&&p0.n==1){
    const InkBox b=fontInk(p0.f,w.text+p0.start[0],p0.len[0]);
    if(b.any)r=rcMake(p0.x[0]+b.x0,p0.base[0]+b.y0,b.x1-b.x0,b.y1-b.y0);
  }
  int rows = kBandPx / (r.w > 0 ? r.w : 1);
  if (rows < 1) rows = 1;
  for (int y0 = 0; y0 < r.h; y0 += rows) {
    const int bh = (r.h - y0 < rows) ? r.h - y0 : rows;
    for (int i = 0; i < r.w * bh; i++) band_[i] = st.bg;
    for (int k = 0; k < p0.n; k++) fontDraw(band_, r.w, bh, p0.x[k] - r.x, p0.base[k] - (r.y + y0), p0.f, w.text + p0.start[k], p0.len[k], fg);
    if (has2) for (int k = 0; k < p1.n; k++) fontDraw(band_, r.w, bh, p1.x[k] - r.x, p1.base[k] - (r.y + y0), p1.f, w.text2 + p1.start[k], p1.len[k], fg);
    blitR(r.x, r.y + y0, r.w, bh, band_);
  }
  (void)li;
}

void Ui::drawBox(int li, Widget& w) {
  Rect r = w.r;
  if(w.style==ST_SMALL){r.y+=2;r.h-=4;} // visual 28px, hit area remains 32px
  const Style st = kStyles[w.style];
  uint16_t fill = st.bg, fg = st.fg, fg2 = st.fg, border = st.border;
  int bw = 1;
  const bool isStop = (w.flags & F_STOP) != 0;
  if (w.kind == K_FIELD) fg = C_TEXT2;
  if (w.kind == K_ROW) fg2 = C_TEXT2;
  if (w.flags & F_DISABLED) { fill = (w.kind == K_CHIP) ? fill : C_BTN; fg = fg2 = C_DIS_FG; border = C_LINE; }
  if (w.flags & F_ON) { fill = C_TEAL; fg = fg2 = C_DARK; border = C_TEAL; }
  if (w.flags & F_PRESSED) { fill = isStop ? C_STOP_PRESS : C_PRESS; border = C_LINE; if (!isStop) fg = fg2 = C_TEXT; }
  if (w.flags & F_SEL) { border = C_SELECT; bw = 2; }
  if (w.flags & F_EDIT) { border = C_EDITRED; bw = 2; }
  const uint16_t outside = isStop ? C_BG : (li >= 0 ? L_[li].bg : C_BG);
  const bool flat=w.style==ST_FLAT_ROW||w.style==ST_BROWSER;
  const bool form=(w.style==ST_FORM_FIELD||w.style==ST_SEGMENT)&&w.kind==K_FIELD;
  const int rad = w.style==ST_CIRCLE?r.h/2:isStop ? 6 : (r.h >= 28 ? 4 : 3);
  if(flat){fill=(w.flags&(F_SEL|F_PRESSED))?C_TEAL_DK:C_BG;fg=C_TEXT;fg2=C_TEAL_TXT;bw=0;}
  if(form){fill=C_BG;fg=C_TEXT2;fg2=C_TEAL_TXT;bw=0;}
  if(w.style==ST_SEGMENT&&w.kind==K_BUTTON){fill=(w.flags&F_ON)?C_TEAL_DK:C_BG;fg=(w.flags&F_ON)?C_TEAL_TXT:C_TEXT2;fg2=fg;border=C_LINE;bw=1;}
  Placed p0, p1;
  placeText(w, 0, &p0);
  placeText(w, 1, &p1);
  const bool hold = (w.flags & F_HOLD) != 0 && (w.flags & F_PRESSED);
  const int hw = r.w - 20;
  const int hfill = hold ? (int)((long)hw * (w.val < 0 ? 0 : (w.val > 1000 ? 1000 : w.val)) / 1000) : 0;
  int rows = kBandPx / r.w;
  if (rows < 1) rows = 1;
  for (int y0 = 0; y0 < r.h; y0 += rows) {
    const int bh = (r.h - y0 < rows) ? r.h - y0 : rows;
    for (int yy = 0; yy < bh; yy++) {
      const int y = y0 + yy;
      uint16_t* row = band_ + yy * r.w;
      for (int x = 0; x < r.w; x++) {
        uint16_t c;
        if (!inRound(x, y, r.w, r.h, rad)) c = outside;
        else if (!inRound(x - bw, y - bw, r.w - 2 * bw, r.h - 2 * bw, rad > bw ? rad - bw : 0)) c = border;
        else c = fill;
        if(flat){
          c=(y==r.h-1)?C_LINE:fill;
          int cx=r.w-10,cy=r.h/2;
          if(!(screen_==SC_SETMENU&&w.text2&&*w.text2)&&x>=cx-5&&x<=cx&&abs(abs(y-cy)-(cx-x))<=0)c=C_TEXT2;
          if(w.style==ST_BROWSER){
            bool icon=w.val?((x>=7&&x<=22&&y>=cy-4&&y<=cy+6&&(x==7||x==22||y==cy-4||y==cy+6))||(x>=7&&x<=13&&y>=cy-7&&y<=cy-4&&(x==7||x==13||y==cy-7))):
              (x>=9&&x<=20&&y>=cy-7&&y<=cy+7&&(x==9||x==20||y==cy-7||y==cy+7||((y==cy-2||y==cy+2)&&x>=12&&x<=17)));
            if(icon)c=C_TEAL;
          }
        }
        if(form){c=y==r.h-1?C_LINE:C_BG;
          if(w.style==ST_SEGMENT&&y>=18){if((x<r.w/2)==(w.val>0))c=C_TEAL_DK;if(x==r.w/2)c=C_LINE;}
          if(w.style==ST_FORM_FIELD&&x>=r.w-15&&x<=r.w-7&&y>=r.h-12&&y<=r.h-8&&abs(x-(r.w-11))==r.h-8-y)c=C_TEXT2;
        }
        if(w.style==ST_NAV&&li==0&&w.id==1&&x>=12&&x<=20&&abs(abs(y-r.h/2)-(x-12))<=1)c=C_TEXT;
        if(w.style==ST_OPEN_FIELD&&y==r.h-2&&(screen_==SC_MANUAL&&w.id==MA_TARGET?(x>=80&&x<r.w-8):(x>=r.w/4&&x<3*r.w/4)))c=C_TEAL;   // Main113: under the value of the one-row target
        if (hold && c == fill && y >= r.h - 8 && y < r.h - 3 && x >= 10 && x < r.w - 10) c = (x - 10 < hfill) ? C_TEAL : C_LINE;
        row[x] = c;
      }
    }
    for (int k = 0; k < p0.n; k++) fontDraw(band_, r.w, bh, p0.x[k] - r.x, p0.base[k] - (r.y + y0), p0.f, w.text + p0.start[k], p0.len[k], fg);
    for (int k = 0; k < p1.n; k++) fontDraw(band_, r.w, bh, p1.x[k] - r.x, p1.base[k] - (r.y + y0), p1.f, w.text2 + p1.start[k], p1.len[k], fg2);
    blitR(r.x, r.y + y0, r.w, bh, band_);
  }
}

void Ui::drawBar(Widget& w, bool partial) {
  const Rect r = w.r;
  const Style st = kStyles[w.style];
  const int ix = r.x + 2, iw = r.w - 4;
  int v = w.val < 0 ? 0 : (w.val > 1000 ? 1000 : w.val);
  int ov = w.drawn_val < 0 ? 0 : (w.drawn_val > 1000 ? 1000 : w.drawn_val);
  const int nf = (int)((long)iw * v / 1000), of = (int)((long)iw * ov / 1000);
  if (partial) {
    if (nf > of) fillR(rcMake(ix + of, r.y + 2, nf - of, r.h - 4), st.fg);
    else if (nf < of) fillR(rcMake(ix + nf, r.y + 2, of - nf, r.h - 4), st.bg);
  } else {
    fillR(r, st.border);
    fillR(rcMake(ix, r.y + 2, iw, r.h - 4), st.bg);
    if (nf > 0) fillR(rcMake(ix, r.y + 2, nf, r.h - 4), st.fg);
  }
}

// Main118 numeral layout. cmH2O numerals carry one '.', which the tabular D40 table advances by a full digit (a hole in
// "1000. 0", and "1000.0" / "-999.9" no longer fitting the 5-digit 136 px numerals). The numeral widget alone advances '.' by its
// ink plus the digit side bearing on each side; every other character keeps the tabular advance, so digits keep fixed columns
// while the integer digit count is unchanged. Slots = what fits one '.' plus whole digits (5 digits + '.' in 136 px; 8 in 192 px
// and 7 in 168 px as before). A character whose slot position changes (digit count / sign change) erases its old ink at the old
// position and draws at the new one; unmoved slots keep the unchanged single combined old|new ink-span repaint.

int Ui::numeralWidth(const char* t) const {
  const NumGeo n = numGeo(); int w = 0;
  for (; t && *t; ++t) w += numAdv(n, *t);
  return w;
}

// one slot repaint at pen x (relative to the widget): clear the ink of oldc, draw newc; only the union ink row spans are written
void Ui::numeralGlyph(const Rect& r, const Style& st, int x, char oldc, char newc) {
  const NumGeo n = numGeo();
  const int base = r.h / 2 + fontCenterOff(FONT_D40);
  int x0 = 1 << 14, x1 = -(1 << 14), lo = r.h, hi = 0; bool ink = false;
  const char both[2] = {oldc, newc};
  for (int j = 0; j < 2; j++) {
    if (!numInked(both[j])) continue;
    const Glyph g = fontGlyph(FONT_D40, (uint8_t)both[j]);
    const int gx = numPen(n, both[j]) + g.xoff;
    if (g.w) { if (gx < x0) x0 = gx; if (gx + g.w > x1) x1 = gx + g.w; }
    if (g.h) { const int a = base + g.yoff, b = a + g.h; if (a < lo) lo = a; if (b > hi) hi = b; ink = true; }
  }
  if (!ink) return;
  const int y0 = lo < 0 ? 0 : lo, y1 = hi > r.h ? r.h : hi;
  if (x + x0 < 0) x0 = -x;              // never outside the widget rect
  if (x + x1 > r.w) x1 = r.w - x;
  const int bh = y1 - y0, bw = x1 - x0;
  if (bh <= 0 || bw <= 0) return;
  for (int i = 0; i < bw * bh; i++) band_[i] = st.bg;
  char one[2] = {newc, 0};
  if (numInked(newc)) fontDraw(band_, bw, bh, numPen(n, newc) - x0, base - y0, FONT_D40, one, -1, st.fg);
  // Repaint the actual old/new ink row spans, not empty glyph-box corners (unchanged mask technique).
  const int count = bw * bh;
  if (2 * count <= kBandPx) {
    uint16_t* mask = band_ + count;
    const uint16_t clear = 0x0000, mark = 0xffff;
    for (int k = 0; k < count; ++k) mask[k] = clear;
    char prior[2] = {oldc, 0};
    if (numInked(oldc)) fontDraw(mask, bw, bh, numPen(n, oldc) - x0, base - y0, FONT_D40, prior, -1, mark);
    if (numInked(newc)) fontDraw(mask, bw, bh, numPen(n, newc) - x0, base - y0, FONT_D40, one, -1, mark);
    for (int row = 0; row < bh; ++row) {
      int left = 0, right = bw;
      while (left < right && mask[row * bw + left] == clear) ++left;
      while (right > left && mask[row * bw + right - 1] == clear) --right;
      if (right > left) blitR(r.x + x + x0 + left, r.y + y0 + row, right - left, 1, band_ + row * bw + left);
    }
  } else blitR(r.x + x + x0, r.y + y0, bw, bh, band_);
}

void Ui::drawNumeral(Widget& w, bool force) {
  const Rect r = w.r;
  const Style st = kStyles[w.style];
  const NumGeo n = numGeo();
  const int slots = numSlots(n, r.w);
  if (slots < 1) return;
  int ci = w.val & 3;
  char* cache = ncache_[ci];
  if (ncache_fg_[ci] != st.fg) { force=true;ncache_fg_[ci]=st.fg; }
  const char* t = w.text ? w.text : "";
  const int tl = (int)strlen(t);
  const bool left = (w.flags & F_LEFT) != 0;
  char nw[10];
  for (int s = 0; s < slots; s++) { const int ti = left ? s : tl - (slots - s); nw[s] = (ti >= 0 && ti < tl) ? t[ti] : ' '; }
  int ox[10], nx[10];
  numPos(n, cache, slots, left, r.w, ox); numPos(n, nw, slots, left, r.w, nx);
  // 1) moved slots: erase the old ink at the old position (before any new ink is drawn)
  for (int s = 0; s < slots; s++) if (ox[s] != nx[s] && numInked(cache[s])) numeralGlyph(r, st, ox[s], cache[s], ' ');
  // 2) unmoved changed slots: the single combined repaint (Five digits changing at once cost <= 5*25*34 = 4250 px, as before)
  for (int s = 0; s < slots; s++) if (ox[s] == nx[s] && (cache[s] != nw[s] || force)) numeralGlyph(r, st, nx[s], cache[s], nw[s]);
  // 3) moved slots: draw the new ink at the new position
  for (int s = 0; s < slots; s++) if (ox[s] != nx[s] && numInked(nw[s])) numeralGlyph(r, st, nx[s], ' ', nw[s]);
  for (int s = 0; s < slots; s++) cache[s] = nw[s];
  // remainder of the rect outside the slots
  if (force && st.bg!=C_BG) {
    int used = 0; for (int s = 0; s < slots; s++) used += numAdv(n, nw[s]);
    if (used < r.w) fillR(left ? rcMake(r.x + used, r.y, r.w - used, r.h) : rcMake(r.x, r.y, r.w - used, r.h), st.bg);
  }
}

void Ui::drawCross(Widget& w) {
  const Rect r = w.r;
  const Style st = kStyles[w.style];
  for (int i = 0; i < r.w * r.h; i++) band_[i] = st.bg;
  const int cx = r.w / 2, cy = r.h / 2;
  for (int x = 0; x < r.w; x++) band_[cy * r.w + x] = C_AMBER;
  for (int y = 0; y < r.h; y++) band_[y * r.w + cx] = C_AMBER;
  for (int y = 0; y < r.h; y++)
    for (int x = 0; x < r.w; x++) {
      const int dx = x - cx, dy = y - cy, d2 = dx * dx + dy * dy;
      if (d2 >= 49 && d2 <= 64) band_[y * r.w + x] = C_AMBER;
      if (d2 <= 4) band_[y * r.w + x] = C_WHITE;
      if (d2 > 4 && d2 < 49 && (dx == 0 || dy == 0)) band_[y * r.w + x] = st.bg;   // open center gap
    }
  blitR(r.x, r.y, r.w, r.h, band_);
}

void Ui::drawWidget(int li, Widget& w) {
  if (w.flags & F_HIDDEN) return; // setFlag/invalidation restores underlying visible owners
  switch (w.kind) {
    case K_LABEL: drawLabel(li, w); break;
    case K_BUTTON: case K_CHIP: case K_FIELD: case K_ROW: drawBox(li, w); break;
    case K_BAR: drawBar(w, false); break;
    case K_FILL: fillR(w.r, kStyles[w.style].bg); break;
    case K_CROSS: drawCross(w); break;
    case K_DOT:{fillR(w.r,kStyles[w.style].bg);for(int yy=0;yy<w.r.h;++yy)for(int xx=0;xx<w.r.w;++xx){int dx=2*xx+1-w.r.w,dy=2*yy+1-w.r.h;if(dx*dx+dy*dy<=w.r.w*w.r.w)fillR(rcMake(w.r.x+xx,w.r.y+yy,1,1),kStyles[w.style].fg);}break;}
    case K_SLIDER:drawSlider(w);break;
    case K_CLOCK:drawClock(w);break;
    case K_GRAPH: fillR(w.r,C_GBG);if (g_.mode != G_NONE && g_.li == li) graphFullDraw(); else fillR(w.r, C_GBG); break;
    default: break;
  }
}

bool Ui::stopVisible()const{
  // Touch calibration raw target stages: every press is a raw sample at the drawn target (ui_raw_input.cpp), so no mapped STOP/
  // cancel hitbox is shown there; cancel is the 2 s hold / hardware STOP / STOP epoch. Every other screen and stage is unchanged.
  // Main118: also the paused (8) and stopped (7) calibration screens, where a raw tap / 2 s hold owns the whole screen independent of any map
  if(screen_==SC_TOUCHCAL&&(tc_stage_==1||tc_stage_==7||tc_stage_==8)&&!L_[2].present)return false;
  return isStopScreen(screen_)||L_[2].present;}   // R322: single definition (pc_ui.h); settings-family screens never draw/honour STOP; fault overlay keeps it   // R22E: the valve page drives; R22J212: the current-reversal page shows run status
void Ui::drawStop() {
  bool raw_points=screen_==SC_TOUCHCAL&&tc_stage_==1;stop_.text=kStrText[raw_points?S_TR_STOP_CANCEL:S_STOP];stop_.font=kStrFont[raw_points?S_TR_STOP_CANCEL:S_STOP];
  if(!stopVisible()){stop_.flags|=F_HIDDEN;stop_.sig=0;stop_painted_=false;return;}stop_.flags&=(uint16_t)~F_HIDDEN;
  const uint32_t s = widgetSig(stop_);
  if (s == stop_.sig) return;
  drawBox(-1, stop_);
  stop_.sig = s;
  stop_painted_ = true; stop_painted_rect_ = stop_.r;
}

void Ui::drawLayer(int li, bool) {
  Layer& L = L_[li];
  if (!L.present) return;
  if (L.fresh) {
    if (li == 0) fillExcludeStop(L.area, C_BG);
    else {
      fillExcludeStop(L.area, L.bg);
      if (L.bw > 0) {   // frame (4 thin rects), skipping the STOP rect
        const Rect a = L.area;
        const int b = L.bw;
        fillExcludeStop(rcMake(a.x, a.y, a.w, b), L.border);
        fillExcludeStop(rcMake(a.x, a.y + a.h - b, a.w, b), L.border);
        fillExcludeStop(rcMake(a.x, a.y, b, a.h), L.border);
        fillExcludeStop(rcMake(a.x + a.w - b, a.y, b, a.h), L.border);
      }
    }
    for (int i = 0; i < L.n; i++) L.w[i].sig = (L.w[i].flags & F_HIDDEN) ? kHidSig : 0;
    L.fresh = false;
    for (int j = li + 1; j < 4; j++)       // whatever was painted above this layer's area is gone: repaint it
      if (L_[j].present && rcOverlap(L_[j].area, L.area)) L_[j].fresh = true;
  }
  for (int i = 0; i < L.n; i++) {
    Widget& w = L.w[i];
    bool fullyCovered = false;
    for (int j = li + 1; j < 4; ++j) {
      const Layer& upper = L_[j];
      if (!upper.present || !rcOverlap(upper.area, w.r)) continue;
      if (w.r.x >= upper.area.x && w.r.y >= upper.area.y &&
          w.r.x + w.r.w <= upper.area.x + upper.area.w &&
          w.r.y + w.r.h <= upper.area.y + upper.area.h) fullyCovered = true;
    }
    if (fullyCovered) { w.sig = 0; continue; } // retain covered-widget paint deferral
    // Partly covered widgets still own their exposed pixels. Paint them below
    // the overlay, then repaint that overlay in the normal bottom-to-top pass.
    // Skipping the whole widget leaves dirty and fresh frames inconsistent.
    // R22J171: only when the widget actually wrote pixels in this pass (was: unconditionally, before the hidden/signature decision, so an
    // unchanged partly covered widget - e.g. the control-form banner under the edit dialog - cleared and repainted the whole dialog on
    // every 40 ms UI tick). A hidden widget writes nothing here; its pixels are restored through invalidate().
    const bool partly = covered(li, w.r);
    const uint32_t ink0 = ink_;
    do {
    if(w.flags&F_HIDDEN){w.sig=kHidSig;break;}
    const uint32_t s = widgetSig(w);
    if (w.kind == K_NUMERAL && !(w.flags & F_HIDDEN)) {
      drawNumeral(w, w.sig == 0 || w.sig != s);
      w.sig = s;
      break;
    }
    if (w.kind == K_GRAPH && !(w.flags & F_HIDDEN)) {
      if (s != w.sig) { drawWidget(li, w); w.sig = s; g_.dn = 0; }
      else graphFlushDirty();
      break;
    }
    if (s == w.sig) {
      if (w.kind == K_BAR && w.val != w.drawn_val) { drawBar(w, true); w.drawn_val = w.val; }
      else if (w.kind == K_BUTTON && (w.flags & F_HOLD) && w.val != w.drawn_val) {
        // partial redraw: only the progress strip
        const Rect r = w.r;
        const int hw = r.w - 20;
        const int hfill = (int)((long)hw * (w.val < 0 ? 0 : (w.val > 1000 ? 1000 : w.val)) / 1000);
        fillR(rcMake(r.x + 10, r.y + r.h - 8, hfill, 5), C_TEAL);
        fillR(rcMake(r.x + 10 + hfill, r.y + r.h - 8, hw - hfill, 5), C_LINE);
        w.drawn_val = w.val;
      }
      break;
    }
    // Every lower widget owns the pixels it redraws, not only clock canvases.
    // In particular a status button covers its later-painted status dot.
    for(int j=i+1;j<L.n;++j)if(rcOverlap(w.r,L.w[j].r))L.w[j].sig=0;
    drawWidget(li, w);
    w.sig = s;
    w.drawn_val = w.val;
    } while (0);
    if(ink_!=ink0 && stopVisible() && rcOverlap(w.r,stopRect()))stop_.sig=0;
    if (partly && ink_ != ink0)
      for (int j = li + 1; j < 4; ++j)
        if (L_[j].present && rcOverlap(L_[j].area, w.r)) L_[j].fresh = true;
  }
}

void Ui::drawAll() {
  if(!be_.renderEnter()){force_=true;return;}
  // Global control paint ownership outlives any dialog's damage rectangle.
  // Restore the LAST painted footprint before changing hidden/cache state.
  if(stop_painted_&&(!stopVisible()||stop_.r.x!=stop_painted_rect_.x||stop_.r.y!=stop_painted_rect_.y||stop_.r.w!=stop_painted_rect_.w||stop_.r.h!=stop_painted_rect_.h)){
    invalidate(stop_painted_rect_);stop_.sig=0;
  }
  rd_.beginDraw();
  // pending region invalidations (closed layers / expired toast): repaint what lies underneath
  for (int k = 0; k < ninval_; k++) {
    const Rect r = inval_[k];
    const int origin = inval_origin_[k];
    for (int li = 0; li < 3; li++) {
      Layer& L = L_[li];
      if (!L.present || !rcOverlap(L.area, r)) continue;
      // R21: a layer above the change's origin lost no pixels to it (e.g. a Review widget hiding under the Details dialog).
      if (li > origin) continue;
      // R21: wholly under a present upper layer the restored pixels would be invisible; filling them anyway painted under-
      // layer background over the overlay and forced that overlay to repaint in full. The upper layer keeps its own pixels,
      // and it handles r itself when it is at or below origin. Uncovered or partly covered damage keeps the existing path.
      bool under = false;
      for (int j = li + 1; j < 4; ++j) {
        const Layer& U = L_[j];
        if (U.present && r.x >= U.area.x && r.y >= U.area.y && r.x + r.w <= U.area.x + U.area.w && r.y + r.h <= U.area.y + U.area.h) under = true;
      }
      if (under) continue;
      if (li >= 1 && !(r.x >= L.area.x && r.y >= L.area.y && r.x + r.w <= L.area.x + L.area.w && r.y + r.h <= L.area.y + L.area.h)) {
        L.fresh = true;     // partial overlap with a dialog frame: repaint the whole dialog
        continue;
      }
      int x0 = r.x > L.area.x ? r.x : L.area.x, y0 = r.y > L.area.y ? r.y : L.area.y;
      int x1 = (r.x + r.w < L.area.x + L.area.w) ? r.x + r.w : L.area.x + L.area.w;
      int y1 = (r.y + r.h < L.area.y + L.area.h) ? r.y + r.h : L.area.y + L.area.h;
      if (x1 > x0 && y1 > y0) {
        // Restore the entire damaged footprint, not only rectangles wholly
        // uncovered. Partial coverage cannot retain obsolete background ink.
        fillExcludeStop(rcMake(x0, y0, x1 - x0, y1 - y0), L.bg);
        for (int j = li + 1; j < 4; ++j)
          if (L_[j].present && rcOverlap(L_[j].area, r)) L_[j].fresh = true;
      }
      for (int i = 0; i < L.n; i++) if (rcOverlap(L.w[i].r, r)) L.w[i].sig = 0;
    }
  }
  ninval_ = 0;
  for (int li = 0; li < 4; li++) drawLayer(li, false);
  drawStop();
  rd_.endDraw();
  be_.renderExit();
  passes_++;
  pending_ = false;
}

// ---------------------------------------------------------------- helpers shared by screens
bool Ui::running() const {
  const Snapshot& s = be_.snapshot();
  return s.state == RunState::Run || s.state == RunState::Jog || s.state == RunState::Cal ||
         s.phase == ProgPhase::Delay || s.phase == ProgPhase::Running;
}

const char* Ui::lockReason() const { return running() ? kStrText[S_LOCK_TOAST] : nullptr; }

void Ui::toast(const char* s) {
  if (modal_ == M_KEYPAD || modal_ == M_KEYBOARD) return;      // those screens use inline messages
  copyUtf8(toast_buf_, sizeof(toast_buf_), s);
  toast_until_ = now_ + (uint32_t)kToastMs;
  if (!L_[3].present) {
    openLayer(3, rcMake(68, 2, 248, 28), C_AMBER_DK, C_AMBER_DK, 0, false);
    addW(3, K_CHIP, 1, 68, 2, 248, 28, ST_TOAST, 0);
  }
  Widget& w = L_[3].w[0];
  w.text = toast_buf_; w.font = FONT_14;
  force_ = true;
}
void Ui::toastStr(int sid) { toast(kStrText[sid]); }
void Ui::closeToast() { closeLayer(3); }

void Ui::startResultToast(StartResult r) {
  int s = -1;
  switch (r) {
    case StartResult::Ok: closeToast();return;
    case StartResult::AlreadyRunning: s = S_SR_ALREADY; break;
    case StartResult::NotStopped: s = S_SR_NOTSTOPPED; break;
    case StartResult::FaultLatched: s = S_SR_FAULT; break;
    case StartResult::NoPressure: s = S_SR_NOPRESSURE; break;
    case StartResult::NoZero: s = S_SR_NOZERO; break;
    case StartResult::NoCurrent: s = S_SR_NOCURRENT; break;
    case StartResult::OutputDisabled: s = S_SR_OUTPUT; break;
    case StartResult::NoProgram: s = S_SR_NOPROG; break;
    case StartResult::TargetRange: s = S_SR_TARGET; break;
    case StartResult::Busy: s = S_SR_BUSY; break;
    case StartResult::Untuned: s=S_PID_REQUIRED;break;
    case StartResult::Pending: s=S_SR_PENDING;break;   // R22J: accepted, starts when its wait ends
    case StartResult::NoCutoff: break;  // retired Manual-only result; keep enum compatibility until Engine follow-up
    default: s = S_SR_BAD; break;
  }
  toastStr(s);
}
void Ui::fileResultToast(FileResult r) {
  int s = -1;
  switch (r) {
    case FileResult::Ok: return;
    case FileResult::NoSd: s = S_FR_NOSD; break;
    case FileResult::NotFound: s = S_FR_NOTFOUND; break;
    case FileResult::Exists: s = S_FR_EXISTS; break;
    case FileResult::BadName: s = S_FR_BADNAME; break;
    case FileResult::Corrupt: s = S_FR_CORRUPT; break;
    case FileResult::Full: s = S_FR_FULL; break;
    case FileResult::Busy: s = S_FR_BUSY; break;
    default: s = S_FR_IO; break;
  }
  if(modal_==M_KEYBOARD){kb_msg_=s;keyboardRefresh();return;}
  toastStr(s);
}
void Ui::applyResultToast(SetResult r, bool limited) {
  if (r == SetResult::Ok && limited) toastStr(S_SET_SAVED_LIMITED);   // R22J171: durably saved, the LIMITED warning is kept
  else setResultToast(r);
}
void Ui::setResultToast(SetResult r) {
  switch (r) {
    case SetResult::Ok: toastStr(S_T_APPLIED); break;
    case SetResult::Range: toastStr(S_SET_RANGE); break;
    case SetResult::Busy: toastStr(S_SET_BUSY); break;
    case SetResult::Provisional: toastStr(S_SET_PROVISIONAL); break;   // R22J: LIMITED candidate active in RAM only
    default: toastStr(S_SET_IO); break;
  }
}

// ---------------------------------------------------------------- navigation
void Ui::rebuildScreen() {
  stop_.sig=0; // cached content belongs to the screen/overlay lifetime, not just its text
  hold_idx_ = -1; hold_fired_ = false; hold_layer_ = -1;
  const bool newScreen = (last_built_screen_ != (int)screen_);
  last_built_screen_ = (int)screen_;
  layerClear(0);
  L_[0].present = true; L_[0].fresh = newScreen; L_[0].area = rcMake(0, 0, kScreenW, kScreenH);
  if (!newScreen) invalidate(rcMake(0, kHeaderH, kScreenW, kScreenH - kHeaderH));     // same screen: only the changed layout region
  g_.mode = G_NONE; g_.inited = false;
  memset(ncache_, 1, sizeof(ncache_));
  switch (screen_) {
    case SC_HOME: buildHome(); break;
    case SC_MENU: buildMenu(); break;
    case SC_MANUAL: buildManual(); break;
    case SC_PROGLIST: buildProgList(); break;
    case SC_PROGDETAIL: buildProgDetail(); break;
    case SC_PROGRUN: buildProgRun(); break;
    case SC_CREATE: buildCreate(); break;
    case SC_KNOT: case SC_WAVE: case SC_CONTROL: case SC_LIMITS: buildForm(); break;
    case SC_AUTOTUNE: buildAutotune();break;
    case SC_SETUP:buildSetup();break;case SC_INTERP:buildInterp();break;
    case SC_RECORD: buildRecord(); break;
    case SC_SETTINGS: buildSettings(); break;
    case SC_SETMENU: buildSetMenu(); break;   // R322
    case SC_SETADV: buildSetAdv(); break;     // Main118
    case SC_MODEL: buildModel(); break;
    case SC_DIAG: buildDiag(); break;
    case SC_CONNECT: buildConnect(); break;
    case SC_WIFI: buildWifi(); break;
    case SC_RPAIR: buildRpair(); break;
    case SC_CURZERO: buildCurZero(); break;
    case SC_FWSLOT: buildFwSlot(); break;
    case SC_CALPRESS: buildCalPress(); break;
    case SC_PAIR: buildPair(); break;
    case SC_TOUCHCAL: buildTouchCal(); break;
    case SC_INFO: buildInfo(); break;
    case SC_HELP: buildHelp(); break;
    default: buildHome(); break;
  }
  force_ = true;
  pending_ = true;
  next_ms_ = 0;
  last_slot_ui_ = 0xFFFFFFFFu;
}

static bool isExcludedCoreScreen(int sc) {
#if PC_CORE_MINIMAL
  return sc == SC_PROGLIST || sc == SC_PROGDETAIL || sc == SC_PROGRUN || sc == SC_CREATE ||
         sc == SC_KNOT || sc == SC_WAVE || sc == SC_SETUP || sc == SC_INTERP || sc == SC_RECORD ||
         (!PC_CORE_CONNECTION && (sc == SC_WIFI || sc == SC_RPAIR)) || sc == SC_FWSLOT || sc == SC_PAIR;
#else
  (void)sc;
  return false;
#endif
}

void Ui::gotoScreen(int sc, bool push) {
  if (isExcludedCoreScreen(sc)) return;
  vjogEnd();   // Main113: navigation ends a held valve jog (its widget indices do not survive the rebuild)
  const Snapshot nav = be_.snapshot();
  const bool passiveDestination=isSettingsFamily(sc)||sc==SC_HOME||sc==SC_MENU||
    sc==SC_PROGLIST||sc==SC_PROGDETAIL||sc==SC_CREATE||sc==SC_KNOT||sc==SC_WAVE||sc==SC_SETUP||sc==SC_INTERP;
  const bool persistentControl=nav.state==RunState::Run&&
    (nav.source==RunSource::Manual||nav.source==RunSource::Program||
     (nav.source==RunSource::None&&(nav.pend_kind==1||nav.pend_kind==2||nav.pend_kind==4)));
  // Home/settings/authoring are views, not cancellation. Jog/Tune/calibration
  // and crossing into another operation retain their existing Back stop.
  const bool navigationOnly=(screen_==SC_MANUAL||screen_==SC_PROGRUN)&&persistentControl&&passiveDestination;
  if(sc!=screen_&&!navigationOnly&&(screen_==SC_MANUAL||screen_==SC_PROGRUN||screen_==SC_AUTOTUNE||screen_==SC_RECORD||screen_==SC_CALPRESS||screen_==SC_VALVE||screen_==SC_CURZERO)){
    be_.stop(StopReason::Back);release_required_=t_active_;holdCancel();
  }
#if PC_CORE_MINIMAL
  if(sc!=screen_){remote_target_ok_=false;remotePermitSync();}   // Core: leaving/entering a screen revokes the remote START permit at once
#else
  if(sc!=screen_)be_.programView(sc==SC_PROGRUN);
#endif

  if (modal_ != M_NONE) closeModal();   // R322 includes secret zeroization
  keypad_direct_ = false; edit_bound_ = false;   // R22J176
  if (push && nav_n_ < 10) nav_[nav_n_++] = screen_;
  screen_ = (uint8_t)sc;
  if(sc==SC_HELP){help_topic_=-1;help_detail_=0;}
  if(sc==SC_SETUP)setup_confirmed_=false;
  page_ = 0; sel_ = -1; list_sel_ = -1;
  rebuildScreen();
}

void Ui::goBack() {
  int sc = SC_HOME;
  if (nav_n_ > 0) sc = nav_[--nav_n_];
  gotoScreen(sc, false);
}

// ---------------------------------------------------------------- header / chips
void Ui::addHeader(int titleStr, bool back, int titleW) {
  if (back) {
    const int i = addW(0, K_BUTTON, 1, 0, 0, 36, kHeaderH, ST_NAV, 0);
    setPtr(0, i, "", FONT_20B); // real chevron is drawn by the existing box primitive
    setFlag(0, i, F_DENSE, false);
  }
  const int t = addW(0, K_LABEL, 2, back ? 40 : 12, 0, back ? titleW : 128, kHeaderH, ST_LABEL, F_LEFT);
  setStr(0, t, titleStr);
}

// ---------------------------------------------------------------- touch
int Ui::hitTest(int li, int x, int y) const {
  const Layer& L = L_[li];
  for (int i = L.n - 1; i >= 0; i--) {
    const Widget& w = L.w[i];
    if (!interactive(w)) continue;
    if (rcContains(w.r, x, y)) return i;
  }
  return -1;
}

void Ui::holdCancel() {
  if (hold_idx_ >= 0 && hold_layer_ == 0 && hold_idx_ < L_[0].n) L_[0].w[hold_idx_].val = 0;
  hold_idx_ = -1; hold_layer_ = -1; hold_fired_ = false;
}

// ---------------------------------------------------------------- Main113 held valve jog (Manual)
// The GUI owns at most one held jog: started on a fresh Down inside the button, renewed by Ui::tick only while that same touch is
// still down, inside, fresh (a physical contact sample at most kJogTouchFreshMs old; an emulated touch before its fixed hold deadline),
// in the same epoch and with no dialog over it. The MCU owner (Engine) keeps its own finite touch lease and native output lease,
// so a stalled GUI task or touch source ends the output without this code running.
void Ui::vjogStart(int idx) {
  const Widget& w = L_[0].w[idx];
  uint32_t id = 0, cmd = touch_epoch_;
  const StartResult r = be_.valveHoldAt(w.id == MA_VJOG_OPEN ? Dir::Open : Dir::Close, touch_epoch_, &id, &cmd);
  if (r != StartResult::Ok || !id) { startResultToast(r); return; }
  // an explicit replacement by this request advanced the epoch itself: this touch continues in the operation's epoch (a later STOP still ends it)
  if (seen_epoch_ == touch_epoch_) seen_epoch_ = cmd;
  touch_epoch_ = cmd;
  vjog_id_ = id; vjog_idx_ = idx; valve_hide_id_ = 0;
  force_ = true;
}
void Ui::vjogTick(uint32_t now) {
  if (!vjog_id_) return;
  const bool fresh = touch_until_valid_ ? (int32_t)(now - touch_until_) < 0 : (int32_t)(now - touch_last_ms_) <= kJogTouchFreshMs;
  const bool own = t_active_ && !t_consumed_ && t_layer_ == 0 && t_idx_ == vjog_idx_ && t_inside_ && !release_required_ &&
                   screen_ == SC_MANUAL && !L_[1].present && !L_[2].present && vjog_idx_ >= 0 && vjog_idx_ < L_[0].n &&
                   (L_[0].w[vjog_idx_].id == MA_VJOG_CLOSE || L_[0].w[vjog_idx_].id == MA_VJOG_OPEN) &&
                   !(L_[0].w[vjog_idx_].flags & (F_DISABLED | F_HIDDEN)) && touch_epoch_ == be_.inputEpoch();
  if (!own) { vjogEnd(); return; }
  if (!fresh) { vjogEnd(true); return; }
  if (!be_.valveHoldRenewAt(vjog_id_, touch_epoch_)) vjogEnd();   // the operation already ended (lease, endpoint, STOP, fault)
}
void Ui::vjogEnd(bool lost) {
  if (!vjog_id_) return;
  be_.valveHoldEnd(vjog_id_, lost);
  vjog_id_ = 0; vjog_idx_ = -1;
  force_ = true;
}

void Ui::touchDown(const TouchEvent& e) {
  down_x_=e.x;down_y_=drag_y_=e.y;dragging_=false;
  // 1) STOP: first thing in the touch path, on DOWN, regardless of any modal / edit / hold state.
  if (stopVisible() && rcContains(stopRect(), e.x, e.y)) {
    be_.stop(StopReason::User);
    vjogEnd();
    holdCancel();
    if (t_active_ && t_layer_ >= 0 && t_idx_ >= 0 && t_idx_ < L_[t_layer_].n) L_[t_layer_].w[t_idx_].flags &= (uint16_t)~F_PRESSED;
    t_active_ = true; t_consumed_ = true; t_layer_ = -1; t_idx_ = -1; t_inside_ = false;
    stop_.flags |= F_PRESSED;
    force_ = true;
    return;
  }
  // 1b) Main116 v4 (owner: "탈출 중에는 화면이나 다른 명령 무시허게 해도 돼. 보호 기능이니 우선적으로 작동해야지."): while an earned endpoint
  // escape is pending or driving, every touch but STOP above is ignored: no activation, navigation, Back stop or new command. Ending a held
  // jog's touch is its release, which the escape does not depend on.
  { const Snapshot& s = be_.snapshot();
    if (s.backoff.state == kBoPending || s.backoff.state == kBoActive) {
      if (t_active_ && t_layer_ >= 0 && t_idx_ >= 0 && t_idx_ < L_[t_layer_].n) L_[t_layer_].w[t_idx_].flags &= (uint16_t)~F_PRESSED;
      stop_.flags &= (uint16_t)~F_PRESSED; holdCancel(); vjogEnd();
      t_active_ = true; t_consumed_ = true; t_layer_ = -1; t_idx_ = -1; t_inside_ = false;
      return;
    } }
  // 2) a new touch supersedes an unfinished one (lost Up): release visuals, no activation
  if (t_active_) {
    if (t_layer_ >= 0 && t_idx_ >= 0 && t_idx_ < L_[t_layer_].n) L_[t_layer_].w[t_idx_].flags &= (uint16_t)~F_PRESSED;
    stop_.flags &= (uint16_t)~F_PRESSED;
    holdCancel();
  }
  vjogEnd();   // Main113: a new touch never inherits a held valve jog
  t_active_ = true; t_consumed_ = false; t_layer_ = -1; t_idx_ = -1; t_inside_ = false;
  t_x_ = e.x; t_y_ = e.y; touch_last_ms_ = e.t_ms;
  // top blocking layer decides
  int top = -1;
  for (int li = 2; li >= 0; li--) if (L_[li].present && L_[li].blocks) { top = li; break; }
  if (top < 0) return;
  const int idx = hitTest(top, e.x, e.y);
  if(screen_==SC_RPAIR&&pair_accept::ui().seq.load()){
    const bool hit=top==0&&idx>=0&&L_[top].w[idx].id==RP_PAIR;
    pair_accept::stage(hit?pair_accept::Hit:pair_accept::BlockedHit);
  }
  if (idx < 0) {
    if (top == 0 && screen_ == SC_TOUCHCAL) tcCollect(e, false);   // calibration samples only on empty screen area
    return;
  }
  Widget& w = L_[top].w[idx];
  t_layer_ = top; t_idx_ = idx; t_inside_ = true;
  if(w.kind==K_SLIDER)dragValue(e.x);
  if (!(w.flags & F_DISABLED)) {
    w.flags |= F_PRESSED;
    if (w.flags & F_HOLD) { hold_layer_ = top; hold_idx_ = idx; hold_t0_ = e.t_ms; hold_fired_ = false; w.val = 0; }
    // Main113: a held valve jog starts on this fresh Down (its epoch was checked by onTouch) and lives only while this touch holds it
    if (top == 0 && screen_ == SC_MANUAL && (w.id == MA_VJOG_CLOSE || w.id == MA_VJOG_OPEN)) vjogStart(idx);
  }
  force_ = true;
}

void Ui::touchMove(const TouchEvent& e) {
  if(t_active_&&screen_==SC_PROGLIST&&modal_==M_NONE&&down_y_>=kPlRowY&&down_y_<kPlRowY+kPlRows*kPlRowH){   // Main124h: the row band
    int distance=e.y-down_y_;if(distance>12||distance<-12){dragging_=true;t_consumed_=true;holdCancel();if(t_layer_>=0&&t_idx_>=0)W(t_layer_,t_idx_).flags&=(uint16_t)~F_PRESSED;
      int rows=(drag_y_-e.y)/kPlRowH;if(rows){scroll_offset_+=rows;int max=list_total_>kPlRows?list_total_-kPlRows:0;if(scroll_offset_<0)scroll_offset_=0;if(scroll_offset_>max)scroll_offset_=max;drag_y_=e.y;listReload();}force_=true;return;}
  }
  if(t_active_&&t_layer_==0&&t_idx_>=0&&W(0,t_idx_).kind==K_SLIDER){dragValue(e.x);force_=true;return;}
  if (!t_active_ || t_consumed_) return;
  t_x_ = e.x; t_y_ = e.y; touch_last_ms_ = e.t_ms;
  if (t_layer_ < 0 && screen_ == SC_TOUCHCAL && modal_ == M_NONE && !L_[2].present) { tcCollect(e, false); return; }
  if (t_layer_ < 0 || t_idx_ < 0) return;
  Widget& w = L_[t_layer_].w[t_idx_];
  const bool inside = rcContains(w.r, e.x, e.y);
  if (inside != t_inside_) {
    t_inside_ = inside;
    if (!(w.flags & F_DISABLED)) { if (inside) w.flags |= F_PRESSED; else w.flags &= (uint16_t)~F_PRESSED; }
    if (!inside && (w.flags & F_HOLD)) holdCancel();
    if (!inside && vjog_id_ && t_layer_ == 0 && t_idx_ == vjog_idx_) vjogEnd();   // Main113: slide-out ends it; sliding back never restarts
    force_ = true;
  }
}

void Ui::touchUp(const TouchEvent& e) {
  if (!t_active_) return;
  vjogEnd();   // Main113: release ends a held valve jog
  const bool consumed = t_consumed_;
  const int li = t_layer_, idx = t_idx_;
  const bool wasHold = (hold_idx_ >= 0);
  const bool fired = hold_fired_;
  const bool tIn = t_inside_;
  t_active_ = false; t_consumed_ = false; t_layer_ = -1; t_idx_ = -1;
  stop_.flags &= (uint16_t)~F_PRESSED;
  force_ = true;
  if (consumed) {pair_accept::stage(pair_accept::Consumed);return;} // unchanged STOP ownership
  if (li < 0 && screen_ == SC_TOUCHCAL && modal_ == M_NONE && !L_[2].present) { tcCollect(e, true); return; }
  if (li < 0 || idx < 0 || idx >= L_[li].n) {pair_accept::stage(pair_accept::BlockedHit);return;}
  Widget& w = L_[li].w[idx];
  w.flags &= (uint16_t)~F_PRESSED;
  if (li == 0 && screen_ == SC_MANUAL && (w.id == MA_VJOG_CLOSE || w.id == MA_VJOG_OPEN)) return;   // Main113: no release-triggered start
  const bool inside = tIn;     // position tracked from Down/Move; the Up event's own coordinates are not trusted
  if (w.flags & F_HOLD) {
    const bool tooShort = wasHold && !fired && inside && !(w.flags & F_DISABLED);
    holdCancel();
    pair_accept::stage(pair_accept::Hold);
    if (tooShort) toastStr(S_HOLD_HINT);
    return;
  }
  if (!inside) {pair_accept::stage(pair_accept::Outside);return;}
  activate(li, idx);
}

void Ui::onTouch(const TouchEvent& e) {
  if(e.type==TouchEvent::Raw){rawInput(e);return;}
  const int pi=screen_==SC_RPAIR?findWidget(0,RP_PAIR):-1;
  if(e.type==TouchEvent::Down)pair_accept::tracking().store(pi>=0&&rcContains(W(0,pi).r,e.x,e.y));
  if(e.type==TouchEvent::Down&&pi>=0&&rcContains(W(0,pi).r,e.x,e.y))
    pair_accept::begin(e.emulation_id,e.epoch_valid?e.epoch:be_.inputEpoch(),W(0,pi).flags,
      (conn_.remote_enabled?1u:0u)|(conn_.pairing?2u:0u)|(conn_.rfw==RfwXfer::Sending?4u:0u),conn_.seq);
  syncInputEpoch();
  // STOP cannot be filtered by a stale token, modal or release interlock.
  if (e.type == TouchEvent::Down && stopVisible() && rcContains(stopRect(), e.x, e.y)) {
    touchDown(e); return;
  }
  if (e.epoch_valid && e.epoch != be_.inputEpoch()) {
    if(screen_==SC_RPAIR)pair_accept::stage(pair_accept::Epoch);
    holdCancel(); release_required_ = true; return;
  }
  if (release_required_) {
    if(screen_==SC_RPAIR)pair_accept::stage(pair_accept::Interlock);
    if (e.type == TouchEvent::Up) { release_required_ = false; t_active_ = false; }
    return;
  }
  if (e.type == TouchEvent::Down) {
    touch_epoch_ = e.epoch_valid ? e.epoch : be_.inputEpoch();
    touch_serial_ = be_.snapshot().prog_serial;   // R22J142
    touch_until_ = e.hold_until_ms; touch_until_valid_ = e.emulation_id != 0;
  }
  switch (e.type) {
    case TouchEvent::Down: touchDown(e); break;
    case TouchEvent::Move: touchMove(e); break;
    case TouchEvent::Up: touchUp(e); break;
    case TouchEvent::Raw: break;
  }
}

void Ui::syncInputEpoch() {
  const uint32_t epoch = be_.inputEpoch();
  if (seen_epoch_ == epoch) return;
  seen_epoch_ = epoch;
  vjogEnd();   // Main113: the operation already ended with the epoch; this only drops the GUI ownership
  if (t_active_ || hold_idx_ >= 0) release_required_ = true;
  if (t_layer_ >= 0 && t_idx_ >= 0 && t_idx_ < L_[t_layer_].n)
    L_[t_layer_].w[t_idx_].flags &= (uint16_t)~F_PRESSED;
  holdCancel(); t_active_ = false; t_consumed_ = true;
  stop_.flags &= (uint16_t)~F_PRESSED;
  force_ = true;
}

void Ui::holdFire() {
  syncInputEpoch();
  // An input-task Up may already be queued while this task resumes at tick (before drain).
  // Never credit elapsed queue/render residence as an indefinitely held emulated contact.
  if (touch_until_valid_ && (int32_t)(now_ - touch_until_) >= 0) { holdCancel(); return; }
  if (release_required_ || touch_epoch_ != be_.inputEpoch()) { holdCancel(); return; }
  if (hold_idx_ < 0 || hold_fired_) return;
  // check the live backend state, not only the cached disabled flag (an external start/fault may arrive on this very tick)
  // Timeline Start is valid while Program is prepared at clock 0, only within
  // the lifecycle state the Down saw.
  { const Snapshot& s = be_.snapshot();
    const bool prep = screen_ == SC_PROGRUN && hold_layer_ == 0 && hold_idx_ >= 0 && hold_idx_ < L_[0].n && L_[0].w[hold_idx_].id == PR_HOLD && s.prog_serial == touch_serial_ &&
                      s.state == RunState::Run && s.source == RunSource::Program && (s.prog_life == kPlAlign || s.prog_life == kPlRearm);
    if ((running() && !prep) || s.state == RunState::Fault || s.fault != Fault::None) { holdCancel(); return; } }
  hold_fired_ = true;
  const int li = hold_layer_, idx = hold_idx_;
  if (li < 0 || idx >= L_[li].n) return;
  L_[li].w[idx].val = 1000;
  activate(li, idx);
}

void Ui::activate(int li, int idx) {
  Widget& w = L_[li].w[idx];
  const bool pair=screen_==SC_RPAIR&&li==0&&w.id==RP_PAIR;
  if(pair)pair_accept::stage((w.flags&F_DISABLED)?pair_accept::Disabled:pair_accept::Activated);
  if (w.flags & F_DISABLED) {
    if (w.flags & F_LOCKED) { const char* r = lockReason(); if (r) toast(r); }
    return;
  }
  force_ = true;
  if (li == 2) { actFault(w.id); return; }
  if (li == 1) { actModal(w.id); return; }
  switch (screen_) {
    case SC_HOME: actHome(w.id); break;
    case SC_MENU: actMenu(w.id); break;
    case SC_MANUAL: actManual(w.id); break;
    case SC_PROGLIST: actProgList(w.id); break;
    case SC_PROGDETAIL: actProgDetail(w.id); break;
    case SC_PROGRUN: actProgRun(w.id); break;
    case SC_CREATE: actCreate(w.id); break;
    case SC_KNOT: case SC_WAVE: case SC_CONTROL: case SC_LIMITS: actForm(w.id); break;
    case SC_AUTOTUNE: actAutotune(w.id);break;
    case SC_SETUP:actSetup(w.id);break;case SC_INTERP:actInterp(w.id);break;
    case SC_RECORD: actRecord(w.id); break;
    case SC_SETTINGS: actSettings(w.id); break;
    case SC_SETMENU: actSetMenu(w.id); break;   // R322
    case SC_SETADV: actSetAdv(w.id); break;     // Main118
    case SC_MODEL: actModel(w.id); break;
    case SC_DIAG: actDiag(w.id); break;
    case SC_CONNECT: actConnect(w.id); break;
    case SC_WIFI: actWifi(w.id); break;
    case SC_RPAIR: actRpair(w.id); break;
    case SC_CURZERO: actCurZero(w.id); break;
    case SC_FWSLOT: actFwSlot(w.id); break;
    case SC_CALPRESS: actCalPress(w.id); break;
    case SC_PAIR: actPair(w.id); break;
    case SC_TOUCHCAL: actTouchCal(w.id); break;
    case SC_INFO: actInfo(w.id); break;
    case SC_HELP: actHelp(w.id); break;
    default: break;
  }
}

// ---------------------------------------------------------------- begin / tick
void Ui::begin() {
  if(!begun_){boot_window_=be_.nowMs();boot_seen_=false;boot_holding_=false;}
  seen_epoch_ = be_.inputEpoch();
  begun_ = true;
  nav_n_ = 0;
  screen_ = SC_HOME;
  modal_ = M_NONE;
  rebuildScreen();
  const Snapshot& s = be_.snapshot();
  slot_new_ = true;
  updateHome(s);
  stop_.sig = 0;
  drawAll();
  force_ = false;
  next_ms_ = now_ + 40;
}

void Ui::trackSnapshot(const Snapshot& s, uint32_t now) {
  // Main116 v4: screen ownership is not a reason to end an earned endpoint escape (pending or driving); it applies again after it
  const bool escaping=s.backoff.state==kBoPending||s.backoff.state==kBoActive;
  if(s.state==RunState::Jog&&screen_!=SC_MANUAL&&!escaping)be_.stop(StopReason::Back);   // Main113 v3: only Manual owns a direct valve operation (the R22E page is removed)
  bool active=s.state==RunState::Run;
  // R322: navigation / settings are passive views, never a stop request. Work-screen ownership remains enforced elsewhere.
  const bool authoringView=screen_==SC_PROGLIST||screen_==SC_PROGDETAIL||screen_==SC_CREATE||
    screen_==SC_KNOT||screen_==SC_WAVE||screen_==SC_SETUP||screen_==SC_INTERP;
  const bool passiveView=isSettingsFamily(screen_)||screen_==SC_HOME||screen_==SC_MENU||authoringView;
  if(active&&!passiveView&&!escaping&&((s.source==RunSource::Manual&&screen_!=SC_MANUAL)||(s.source==RunSource::Program&&screen_!=SC_PROGRUN)||(s.source==RunSource::None&&screen_!=SC_AUTOTUNE))){be_.stop(StopReason::Back);active=false;}
  if(active&&!previous_active_ui_)closeToast();
  previous_active_ui_=active;
  // latched fault -> modal dialog (once per fault episode); cleared fault -> close it
  const bool faulted = (s.state == RunState::Fault) || (s.fault != Fault::None);
  if (faulted) {
    if (!fault_seen_) { fault_seen_ = true; fault_dismissed_ = false; }
    if (!fault_dismissed_ && !L_[2].present) openFault();
    if (L_[2].present) updateFault(s);
  } else {
    fault_seen_ = false; fault_dismissed_ = false;
    if (L_[2].present) closeLayer(2);
  }
  if (L_[3].present && (int32_t)(now - toast_until_) >= 0) closeToast();
  const RemoteStatus remote=be_.remote();
  if(remote.refusal_seq!=remote_refusal_seen_){remote_refusal_seen_=remote.refusal_seq;
    if(screen_==SC_PROGRUN)startResultToast(remote.last_start_refusal);
  }
}

#if PC_CORE_MINIMAL
// Core remote START permit (App::remoteView -> App::manual_view_ + shown target): the Manual screen is on top with no modal or overlay layer,
// and its displayed target is the Engine's Manual target. Published only on change.
void Ui::remotePermitSync() {
  const bool p = remote_target_ok_ && screen_ == SC_MANUAL && modal_ == M_NONE && !L_[1].present && !L_[2].present;
  if (p != remote_permit_ || (p && manual_target_ != remote_shown_)) { remote_permit_ = p; remote_shown_ = manual_target_; be_.remoteView(p, manual_target_); }
}
#endif
void Ui::tick(uint32_t now) {
  if (!begun_) begin();
  syncInputEpoch();
  now_ = now;
  if(recovery_owned_){
    raw_recovery_.tick(now);
    if(recovery_epoch_!=be_.inputEpoch())raw_recovery_.cancel();
    // Main118: a target left untouched for 15 s pauses with every collected point kept (was: abort the whole calibration)
    else if(tc_stage_==1&&!raw_recovery_.pressed()&&now-point_since_>15000)tcPause(1);
    if(raw_recovery_.phase()==RawRecovery::Failed&&tc_stage_!=7){tc_stage_=7;tc_ok_=false;tc_cnt_=0;tc_tap_armed_=tc_tap_down_=false;tc_tap_n_=0;rebuildScreen();}
  }
  if (vjog_id_) vjogTick(now);   // Main113: every GUI tick, not only on render ticks
  if (hold_idx_ >= 0 && !hold_fired_) {
    // a dialog opened over the button, or the button became unavailable (state changed): the hold is void
    if (L_[1].present || L_[2].present || hold_layer_ != 0 || hold_idx_ >= L_[0].n || (L_[0].w[hold_idx_].flags & (F_DISABLED | F_HIDDEN))) holdCancel();
    else if ((int32_t)(now - hold_t0_) >= kHoldMs) holdFire();
  }
#if PC_CORE_MINIMAL
  remotePermitSync();   // every GUI tick: a modal / overlay over Manual revokes the remote START permit immediately
#endif
  if (!force_ && (int32_t)(now - next_ms_) < 0) return;
  next_ms_ = now + 40;
  force_ = false;
  const Snapshot& s = be_.snapshot();
#if PC_CORE_MINIMAL
  // The remote START runs the Engine's Manual target: permitted only while it equals the target this Manual screen shows
  // (a console `target` / `start manual` can change the Engine's value without changing the screen's copy).
  remote_target_ok_ = screen_ == SC_MANUAL && manual_inited_ && fabsf(s.target_mmh2o - manual_target_) < 0.05f;
  remotePermitSync();
#endif
  trackSnapshot(s, now);
  const uint32_t slot = now / kHistoryPeriodMs;
  slot_new_ = (slot != last_slot_ui_);
  // hold progress
  if (hold_idx_ >= 0 && hold_layer_ == 0 && hold_idx_ < L_[0].n) {
    int32_t d = (int32_t)(now - hold_t0_);
    if (d < 0) d = 0;
    if (!hold_fired_) L_[0].w[hold_idx_].val = (int16_t)(d >= kHoldMs ? 1000 : d * 1000 / kHoldMs);
  }
  switch (screen_) {
    case SC_HOME: updateHome(s); break;
    case SC_MENU: updateMenu(s); break;
    case SC_MANUAL: updateManual(s); break;
    case SC_PROGLIST: updateProgList(s); break;
    case SC_PROGDETAIL: updateProgDetail(s); break;
    case SC_PROGRUN: updateProgRun(s); break;
    case SC_CREATE: updateCreate(s); break;
    case SC_KNOT: case SC_WAVE: case SC_CONTROL: case SC_LIMITS: updateForm(s); break;
    case SC_AUTOTUNE: updateAutotune(s);break;
    case SC_SETUP:updateSetup(s);break;case SC_INTERP:updateInterp(s);break;
    case SC_RECORD: updateRecord(s); break;
    case SC_SETTINGS: updateSettings(s); break;
    case SC_SETMENU: updateSetMenu(s); break;   // R322
    case SC_SETADV: updateSetAdv(s); break;     // Main118
    case SC_MODEL: updateModel(s); break;
    case SC_DIAG: updateDiag(s); break;
    case SC_CONNECT: updateConnect(s); break;
    case SC_WIFI: updateWifi(s); break;
    case SC_RPAIR: updateRpair(s); break;
    case SC_CURZERO: updateCurZero(s); break;
    case SC_FWSLOT: updateFwSlot(s); break;
    case SC_CALPRESS: updateCalPress(s); break;
    case SC_PAIR: updatePair(s); break;
    case SC_TOUCHCAL: updateTouchCal(s); break;
    case SC_INFO: updateInfo(s); break;
    case SC_HELP: updateHelp(s); break;
    default: break;
  }
  last_slot_ui_ = slot;
  drawAll();
}

}  // namespace pc
