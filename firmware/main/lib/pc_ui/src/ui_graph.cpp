// ui_graph.cpp -- graph widget: sweep (oscilloscope-style) live graph, program graph with actual overlay,
// static program preview. Only changed columns are redrawn; the full graph is drawn once when it appears.
#include "pc_ui.h"
#include "ui_util.h"
#include <string.h>

namespace pc {
using namespace ui;

static const int16_t kNone = (int16_t)-32768;
static const uint32_t kLiveWindowMs = kHistory * kHistoryPeriodMs; // approved 60000ms, independent of pixels
// live width is determined by the native widget, not a fixed playback buffer.
// static const int kLiveCols = 240;    // 240 samples * 250 ms = 60 s

static int scaleQuarter(float mm) {
  return (int)(safeClamp(mm,kPressureScaleMinMmH2O,kPressureCeilMmH2O)*4.0f);
}

static int16_t toQ(float v) {
  return graphQuarter(v);
}

void Ui::graphInit(int li, int wi, uint8_t mode) {
  memset(&g_, 0, sizeof(g_));
  g_.li = li; g_.wi = wi; g_.mode = mode;
  const Rect r = L_[li].w[wi].r;
  g_.x = r.x+3; g_.y = r.y+2; g_.w = r.w > 304 ? 298 : r.w-6; g_.h = r.h-4;
  for (int i = 0; i < 304; i++) { g_.pq[i] = kNone; g_.tq[i] = kNone; g_.mk_idx[i] = -1; }
  g_.ymax4 = scaleQuarter(be_.settings().target_max_mmh2o);
  g_.mk_sel = -1;
  g_.last_col = -1;
  g_.head = -1;
  g_.endpoint = -1;
  g_.vgrid = false;
  g_.inited = false;
  g_.dn = 0;
  L_[li].w[wi].sig = 0;
}

int Ui::graphRow(int16_t q) const {
  const int h = g_.h;
  const long num = graphQuarterMm4(q) * (h - 1);   // Main118: offset code -> quarter-mm (D7)
  long up = (num >= 0) ? (num + g_.ymax4 / 2) / g_.ymax4 : -((-num + g_.ymax4 / 2) / g_.ymax4);
  long row = (h - 1) - up;
  if (row < 0) row = 0;
  if (row > h - 1) row = h - 1;
  return (int)row;
}

bool Ui::graphVisible() const {
  if (g_.mode == G_NONE || !L_[g_.li].present) return false;
  const Widget& w = L_[g_.li].w[g_.wi];
  if (w.sig == 0 || (w.flags & F_HIDDEN)) return false;
  return !covered(g_.li, w.r);
}

void Ui::graphMark(int c0, int c1) {
  if (c0 < 0) c0 = 0;
  if (c1 >= g_.w) c1 = g_.w - 1;
  if (c1 < c0) return;
  // merge with an existing overlapping/adjacent range
  for (int i = 0; i < g_.dn; i++) {
    if (c0 <= g_.d1[i] + 1 && c1 >= g_.d0[i] - 1) {
      if (c0 < g_.d0[i]) g_.d0[i] = c0;
      if (c1 > g_.d1[i]) g_.d1[i] = c1;
      force_ = true;
      return;
    }
  }
  if (g_.dn >= 3) { g_.d0[0] = 0; g_.d1[0] = g_.w - 1; g_.dn = 1; }
  else { g_.d0[g_.dn] = c0; g_.d1[g_.dn] = c1; g_.dn++; }
  force_ = true;
}

void Ui::graphFlushDirty() {
  if (g_.dn == 0) return;
  for (int i = 0; i < g_.dn; i++) {
    int c = g_.d0[i];
    while (c <= g_.d1[i]) {
      int n = g_.d1[i] - c + 1;
      const int maxn = kBandPx / (g_.h > 0 ? g_.h : 1);
      if (n > maxn) n = maxn;
      graphDrawCols(c, n);
      c += n;
    }
  }
  g_.dn = 0;
}

void Ui::graphFullDraw() {
  const int maxn = kBandPx / g_.h;
  for (int c = 0; c < g_.w; c += maxn) {
    int n = g_.w - c;
    if (n > maxn) n = maxn;
    graphDrawCols(c, n);
  }
  g_.dn = 0;
}

// Render columns c0..c0+n-1 into band_ (row-major n x h) and blit once.
void Ui::graphDrawCols(int c0, int n) {
  const int h = g_.h;
  if (n <= 0 || h <= 0) return;
  const bool quietHome = screen_ == SC_HOME || screen_==SC_MANUAL;
  uint16_t* buf = band_;
  for (int k = 0; k < n; k++) {
    const int c = c0 + k;
    int tlo = -1, thi = -1, plo = -1, phi = -1;
    if (g_.tq[c] != kNone) {
      const int t = graphRow(g_.tq[c]);
      int tp = t;
      if (c > 0 && g_.tq[c - 1] != kNone) tp = graphRow(g_.tq[c - 1]);
      tlo = t < tp ? t : tp; thi = t > tp ? t : tp;
    }
    if (g_.pq[c] != kNone) {
      const int p = graphRow(g_.pq[c]);
      int pp = p;
      if (c > 0 && g_.pq[c - 1] != kNone && !(g_.mode==G_LIVE && c==(g_.head+1)%g_.w)) pp = graphRow(g_.pq[c - 1]);
      plo = p < pp ? p : pp; phi = (p > pp ? p : pp) + 1;
      if (phi > h - 1) phi = h - 1;
    }
    const bool cursor = (g_.head == c) && (g_.mode == G_LIVE || g_.mode == G_PROG);
    bool vg = false;
    if (g_.mode == G_LIVE) vg = (c % 40) == 0;
    else vg = (c % (g_.w / 4 > 0 ? g_.w / 4 : 1)) == 0;
    for (int y = 0; y < h; y++) {
      uint16_t col = quietHome ? C_BG : C_GBG;
      if (!quietHome) {
        if (y == h - 1 || c==0) col = C_LINE;
        else if (g_.vgrid && (y == (h - 1) / 2 || vg)) col = C_GRID;
      }
      if (cursor && !quietHome) col = C_CURSOR;
      if (!quietHome && tlo >= 0 && y >= tlo && y <= thi && (g_.mode==G_STATIC||c%6<3)) col = g_.mode==G_STATIC?C_PLINE:C_TARGET;
      if (plo >= 0 && y >= plo && y <= phi) col = quietHome ? C_TEAL : C_PLINE;
      buf[y * n + k] = col;
    }
  }
  // knot markers (5x5 squares)
  if (g_.nmk > 0) {
    for (int k = 0; k < n; k++) {
      const int c = c0 + k;
      for (int dx = -2; dx <= 2; dx++) {
        const int mc = c + dx;
        if (mc < 0 || mc >= g_.w) continue;
        const int mi = g_.mk_idx[mc];
        if (mi < 0) continue;
        const int row = graphRow(g_.mk_q[mi]);
        const bool sel = (mi == g_.mk_sel);
        const int rad = sel ? 3 : 2;
        if (dx < -rad || dx > rad) continue;
        for (int dy = -rad; dy <= rad; dy++) {
          const int y = row + dy;
          if (y < 0 || y >= h) continue;
          if(dx*dx+dy*dy>rad*rad)continue;
          const bool edge = dx*dx+dy*dy>=(rad-1)*(rad-1);
          buf[y * n + k] = sel ? (edge ? C_SELECT : C_DARK) : (edge ? C_TEXT : C_GBG);
        }
      }
    }
  }
  const int endpoint=g_.mode==G_LIVE?g_.endpoint:g_.head;
  if(endpoint>=0&&endpoint<g_.w&&g_.pq[endpoint]!=kNone){
    int row=graphRow(g_.pq[endpoint]);for(int k=0;k<n;++k){int dx=c0+k-endpoint;if(dx<-2||dx>2)continue;for(int dy=-2;dy<=2;++dy){int y=row+dy;if(y>=0&&y<h&&dx*dx+dy*dy<=4)buf[y*n+k]=quietHome?C_TEAL:C_PLINE;}}
  }
  blitR(g_.x + c0, g_.y, n, h, buf);
}

// ---------------------------------------------------------------- live (sweep) graph
void Ui::graphLiveBackfill(uint32_t now) {
  // Fixed time extent; raster interpolation joins only adjacent real samples.
  // Two bounded pixel arrays (1216 bytes), no heap and no control-loop work.
  int16_t pressure[304], target[304];
  for(int c=0;c<g_.w;++c){pressure[c]=kNone;target[c]=kNone;}
  const int oldhead=g_.head, oldend=g_.endpoint;
  g_.head=(int)((uint64_t)g_.live_phase*g_.w/kLiveWindowMs);
  g_.endpoint=-1;
  int previous=-1;uint32_t previous_ms=0;int16_t previous_p=kNone,previous_t=kNone;
  const int count=be_.historyCount();
  for(int i=0;i<count && i<kHistory;++i){
    uint32_t ms=0;float p=0,t=0;bool ok=false;
    if(!be_.historySampleAt(i,&p,&t,&ok,&ms))continue;
    const uint32_t age=now-ms;
    if(age>=kLiveWindowMs){previous=-1;continue;} // also rejects future/out-of-order clock data
    const uint32_t phase=(g_.live_phase+kLiveWindowMs-age)%kLiveWindowMs;
    const int col=(int)((uint64_t)phase*g_.w/kLiveWindowMs);

    const int16_t pq=ok?toQ(p):kNone,tq=toQ(t);
    // Do not join across sweep wrap, invalid acquisition or a delayed/gapped tick.
    if(previous>=0 && col>previous && ms-previous_ms<=kHistoryPeriodMs){
      for(int c=previous+1;c<col;++c){
        if(previous_p!=kNone && pq!=kNone)pressure[c]=(int16_t)(previous_p+(long)(pq-previous_p)*(c-previous)/(col-previous));
        if(previous_t!=kNone && tq!=kNone)target[c]=(int16_t)(previous_t+(long)(tq-previous_t)*(c-previous)/(col-previous));
      }
    }
    pressure[col]=pq;target[col]=tq;
    previous=col;previous_ms=ms;previous_p=pq;previous_t=tq;
    if(i==count-1 && age<=kHistoryPeriodMs && pq!=kNone)g_.endpoint=col;
  }
  for(int c=0;c<g_.w;++c){
    if(g_.pq[c]!=pressure[c] || g_.tq[c]!=target[c])graphMark(c-1,c+1);
    g_.pq[c]=pressure[c];g_.tq[c]=target[c];
  }
  // Erase the entire old disk, not just its center column.
  graphMark(oldend-2,oldend+2);graphMark(g_.endpoint-2,g_.endpoint+2);
  graphMark(oldhead,oldhead);graphMark(g_.head,g_.head);
  g_.last_slot=now;g_.inited=true;
}

void Ui::graphLiveUpdate(uint32_t now) {
  if(g_.mode!=G_LIVE)return;
  const int ymax4=scaleQuarter(be_.settings().target_max_mmh2o);
  Widget& gw=L_[g_.li].w[g_.wi];
  if(!g_.inited){
    g_.live_now=now;g_.live_phase=now%kLiveWindowMs;g_.ymax4=ymax4;
    graphLiveBackfill(now);gw.sig=0;return;
  }
  const uint32_t elapsed=now-g_.live_now;
  g_.live_now=now;
  // Unsigned delta crosses millis rollover without changing the 60s clock.
  // A backward/ambiguous (>2^31) clock jump is a reentry, never future history.
  g_.live_phase=elapsed<=0x7fffffffu?(g_.live_phase+elapsed%kLiveWindowMs)%kLiveWindowMs:now%kLiveWindowMs;
  if(ymax4!=g_.ymax4){g_.ymax4=ymax4;gw.sig=0;}
  if(now-g_.last_slot<kHistoryPeriodMs && elapsed<=0x7fffffffu)return;
  graphLiveBackfill(now);
}

// ---------------------------------------------------------------- program graphs
void Ui::graphLoadProgram(const ProgramData* p, bool markers) {
  for (int i = 0; i < 304; i++) { g_.tq[i] = kNone; g_.mk_idx[i] = -1; }
  g_.nmk = 0;
  if (!p) { g_.ymax4 = scaleQuarter(be_.settings().target_max_mmh2o); return; }
  const int w = g_.w;
  PreparedProgram curve;
  if (!prepareProgram(*p,curve)) return;
  for (int c = 0; c < w; c++) g_.tq[c] = toQ(sampleProgram(curve, w > 1 ? (float)c / (float)(w - 1) : 0.0f));
  g_.ymax4 = scaleQuarter(be_.settings().target_max_mmh2o);
  if (markers && p->meta.source == 1 && p->meta.knot_count >= 2 && p->meta.knot_count <= kMaxKnots) {
    const int n = p->meta.knot_count;
    g_.nmk = n;
    for (int i = 0; i < n; i++) {
      const int col = (int)((long)i * (w - 1) / (n - 1) + 0);
      g_.mk_idx[col] = (int8_t)i;
      g_.mk_q[i] = toQ(p->meta.knots[i]);
    }
  }
  L_[g_.li].w[g_.wi].sig = 0;
}

void Ui::graphProgUpdate(const Snapshot& s) {
 if(g_.mode!=G_PROG)return;
 Widget& widget=L_[g_.li].w[g_.wi];uint32_t generation=be_.runGeneration();
 bool active=s.phase==ProgPhase::Running||s.phase==ProgPhase::Done;
 if(generation!=g_.run_generation){g_.run_generation=generation;for(int j=0;j<304;++j)g_.pq[j]=kNone;g_.head=-1;g_.last_col=-1;widget.sig=0;}
 if(!active){if(s.phase!=ProgPhase::Delay&&g_.head!=-1){g_.head=-1;widget.sig=0;}return;}
 int col=s.duration_ds?(int)((uint64_t)s.elapsed_ds*(g_.w-1)/s.duration_ds):0;
 if(col>=g_.w)col=g_.w-1;
 for(int j=0;j<=col;++j){float pressure=0;int source=(int)((uint64_t)j*303/(g_.w-1));int16_t q=be_.runTraceAt(source,&pressure)?toQ(pressure):kNone;if(g_.pq[j]!=q){g_.pq[j]=q;graphMark(j-1,j+1);}}
 if(g_.head!=col){graphMark(g_.head-1,g_.head+1);graphMark(col-1,col+1);g_.head=col;}g_.last_col=col;
}

}  // namespace pc
