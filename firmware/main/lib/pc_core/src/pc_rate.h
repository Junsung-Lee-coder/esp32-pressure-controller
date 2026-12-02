// pc_rate.h -- R22/R22B/R22C measured-statistics speed identification. Pure: no hardware, clock, storage, allocation or locks.
//
// Every acceptance decision here is "estimate vs its own measured uncertainty", never "response vs a fixed mmH2O number".
// The statistical policy constants below are confidence / sample-policy choices with a stated meaning (see
// docs/R22-ADAPTIVE-SPEED-TUNING.md and docs/R22B-ADAPTIVE-CLOSURE.md); none of them is a plant-response threshold.
//   * Noise model: detrended residual SD of a quiet window, its lag-1 autocorrelation (the BMP280 runs an IIR x2
//     filter, so successive samples are NOT independent) and the observed data resolution (quantization floor).
//   * R22B: the uncertainty of every decision statistic is computed at ITS OWN horizon from the run's empirical
//     variogram (Matheron estimator) of quiet, accepted segments, pooled over the run. Every decision statistic is a
//     contrast (weights summing to zero), whose variance is -sum_ij c_i c_j gamma(|i-j|) for an intrinsically stationary
//     process (Cressie 1993, Statistics for Spatial Data, sec. 2.3) -- no AR(1) or other parametric correlation is
//     assumed, so the long correlation tail of the real gauge (actual90) is carried. A local residual-variance ratio
//     (kappa >= 1) carries a noisier period than the pooled data; the Student-t dof is the pooled within-segment
//     difference count divided by the empirical long-run variance inflation.
//   * Speed (pressure-rate) at a PWM offset is the SUSTAINED in-drive slope minus the pre-drive drift slope, measured
//     from the identified delay + ONE lag constant after the command edge with the lag tail modelled explicitly. The
//     settled response is drift-adjusted (pre-drive trend extrapolated to the post-drive level); the drive-time
//     independent start jump J = settled response - r*T is measured separately: equal drive-ms in opposite directions is
//     NOT equal motion or pressure return.
//   * Per direction, the PWM amplitude bracket [largest stalled, smallest moving] is bisected from the measured
//     outcomes; durations and room are planned from measured lag, noise and (upper-bound) rates.
//   * R22C: the variogram must SUPPORT the horizon of every row decision. Beyond the short range K the run acquires a
//     contiguous quiet segment of at least twice the planned contrast horizon (half-extent rule) and estimates the
//     variogram there (exact lags, then lag classes of >= 30 pairs); the model beyond K is the least concave majorant of
//     those estimates (a concave nondecreasing function with gamma(0) = 0 is a valid one-dimensional variogram, so every
//     contrast variance stays non-negative), never a plateau or an extrapolation past the support. Decision statistics
//     annihilate constants and linear trends, so a deterministic drift's quadratic variogram term cancels in them
//     (Matheron 1973, generalized covariances of order 1). The long-horizon part has few disjoint replicates: each row
//     contrast's quantile uses the Welch-Satterthwaite dof of its variance (short part: the pooled dof; long-horizon
//     excess: the disjoint horizon-length increments of the quiet acquisition), and the acquisition continues until that
//     dof reaches kStatMinDf for the planned contrasts.
#pragma once
#define PC_RATE_VG_HORIZON 1   // R22C: the variogram supports the decision horizon (long-lag acquisition, vgLongAdd / vgLongCommit)
#include <math.h>
#include <stdint.h>
#include "pc_pid.h"
#include "pc_types.h"

namespace pc {

// ---- statistical policy (meaning, not plant thresholds)
static const float kStatZAlpha = 3.0902323f;  // one-sided N(0,1) quantile of the NOMINAL (design) level alpha = 0.001 per decision; the
                                              // achieved level rests on the measured noise model (docs/R22C-HORIZON-CLOSURE.md 5)
static const float kStatZBeta = 1.6448536f;   // one-sided N(0,1) quantile, beta = 0.05: planned detection power (Currie L_D)
static const float kStatKq = 10.0f;           // IUPAC/Currie quantification: relative standard deviation 1/kQ = 10 %
static const float kStatMinDf = 4.0f;         // fewest effective dof for the 4-term t expansion (A&S 26.7.5, <4 % low at df=4)
static const float kStatRhoMax = 0.9f;        // lag-1 autocorrelation estimate clamp (finite AR(1) inflation <= 19)
static const float kGaugeQuantMm = 0.18f / kPaPerMmH2O;   // BMP280 data resolution 0.18 Pa (Bosch BST-BMP280-FL000-00)
static const float kSimcGmTight = 2.96f;      // SIMC gain margin at tau_c = theta, integrating process (Skogestad PID book
                                              // ch.5 robustness table, R/refs/skogestad.txt: GM 2.96, PM 46.9 deg); tau_c >= theta only raises it
constexpr int rateDomainBits322(int n){return n<=1?0:1+rateDomainBits322((n+1)/2);}
// One high input + ceil(log2(400us)) bracket measurements + at most three straight-line residual-dof measurements.
// Capacity is derived from the complete hardware input search, never consumed by rejected rows and never a terminal rule.
static const int kRateMaxAmps = 1 + rateDomainBits322(400) + 3;
static const int kRateMaxRows = 16;           // rectangles per run (= pc_tune_trace.h kTrRateCap; also bounds the stage: u_hi + bisection per direction + room legs)

// Student-t one-sided quantile from the normal quantile z (A&S 26.7.5, four terms). NaN below kStatMinDf.
inline float tQuantile(float z, float df) {
  if (!(df >= kStatMinDf) || !isfinite(df)) return NAN;
  const float z2 = z * z, z3 = z2 * z, z5 = z3 * z2, z7 = z5 * z2;
  return z + (z3 + z) / (4 * df) + (5 * z5 + 16 * z3 + 3 * z) / (96 * df * df) + (3 * z7 + 19 * z5 + 17 * z3 - 15 * z) / (384 * df * df * df);
}
// Upper-tail standard-normal quantile for a small probability p (A&S 26.2.23, |error| < 4.5e-4), p in (0, 0.5].
inline float zUpper(float p) {
  if (!(p > 0)) return INFINITY;
  if (p > 0.5f) p = 0.5f;
  const float t = sqrtf(-2.0f * logf(p));
  return t - (2.515517f + 0.802853f * t + 0.010328f * t * t) / (1 + 1.432788f * t + 0.189269f * t * t + 0.001308f * t * t * t);
}
// Upper chi-square quantile / df (Wilson-Hilferty), for a residual-consistency test with df degrees of freedom.
inline float chi2UpperOverDf(float z, float df) {
  if (!(df >= 1)) return NAN;
  const float a = 2.0f / (9.0f * df), c = 1 - a + z * sqrtf(a);
  return c * c * c;
}
// Variance factor of the mean of m consecutive AR(1) samples relative to sd^2 (exact; 1 for m=1, -> (1+r)/((1-r)m)).
inline float ar1MeanVarFactor(float rho, float m) {
  if (!(m >= 1)) return 1;
  if (!(rho > 0)) return 1 / m;
  const float r = fminf(rho, kStatRhoMax), om = 1 - r;
  const float s = r * (m * om - 1 + powf(r, m)) / (om * om);
  return fmaxf(1 / m, (m + 2 * s) / (m * m));
}

// ---------------------------------------------------------------- R22B empirical variogram of the run's quiet data
// Storage bounds (not statistical choices): the lag range actually USED is data-derived -- half the extent of the first
// admitted quiet reference (the classical variogram rule: estimate lags up to half the data extent, Journel & Huijbregts
// 1978) -- and kVgMaxLag only bounds the table. Accepted segments longer than kVgBuf contribute their last kVgBuf samples.
static const int kVgMaxLag = 32;      // table bound (lags in samples); used range = min(this, first reference / 2)
static const int kVgBuf = 128;        // pending quiet-segment samples (one settled pair or one reference window)
static const int kVgWork = 256;       // contrast scratch: two settled pairs, or one pair and one in-drive window
static const float kVgStepMin = 1e-4f;   // differences below this are float noise of the Pa->mm conversion, not data steps
// R22C long-horizon support (storage bounds; the support actually used is data-derived: half the acquired quiet extent).
static const int kVgHorMax = 384;     // largest supported contrast lag (samples, about 20 s at the 19 Hz gauge): acquisition ring
static const int kVgLongN = 64;       // long-lag entries: lags 33..64 exactly, then classes of 8 lags to 256 and of 16 lags to 384
static const int kVgTailN = kVgMaxLag + kVgLongN;   // model points beyond K (exact lags K+1..32 plus the long entries)
static const int kVgLongSegs = 8;     // committed acquisition segment lengths kept (more segments: their replicates are not counted)
static const uint32_t kVgMinPairs = 30;   // pairs per lag (class) for an estimate (Journel & Huijbregts 1978 p.194; Chiles & Delfiner)
inline int vgLongIdx(int k) { return k <= 64 ? k - 33 : (k <= 256 ? 32 + (k - 65) / 8 : 56 + (k - 257) / 16); }
struct VgLongSums { float s[kVgLongN]; uint32_t c[kVgLongN]; float h[kVgLongN]; };   // semivariance sum, pair count, lag sum
struct VgLong {
  VgLongSums com, pen;                // committed (accepted acquisition segments) and pending (current segment) long-lag sums
  double ps[kVgMaxLag + 1];           // pending short-lag sums (lags 1..32) of the current acquisition segment
  uint32_t pc[kVgMaxLag + 1];
  float ring[kVgHorMax];              // newest samples of the current acquisition segment (ring, head = oldest)
  uint16_t rh, plen;                  // ring head, segment length (samples)
  uint32_t bt;                        // last sample time of the current segment
  uint16_t lsup;                      // committed half-extent support (lags), bounded by kVgHorMax
  uint16_t seg[kVgLongSegs]; uint8_t nseg;   // committed acquisition segment lengths
  // model beyond K (vgModelInto): the least concave nondecreasing majorant of the drift-reduced estimates (gl at the supported
  // points, hl their mean lags; the raw-equivalent variogram is the model + q2 h^2 / 2), q2 the drift reduction, count,
  // model support (lags)
  float gl[kVgTailN]; float hl[kVgTailN]; float q2; uint8_t nl; uint16_t sup;
};
// Lives in the owner-provided heap block (pc_tune_trace.h TuneTrace), never in static DRAM; engine-private (control task).
struct Variogram {
  double s[kVgMaxLag + 1];            // sum over within-segment pairs of (y_{i+k} - y_i)^2 / 2, per lag k
  uint32_t c[kVgMaxLag + 1];          // pair count per lag
  uint32_t n, d;                      // committed samples, committed within-segment successive differences
  uint16_t segs; uint8_t K;           // committed segments, used lag range (0 until the first commit)
  float step;                         // smallest observed data step >= kVgStepMin over every fresh sample of the run (0: none)
  float yl; bool have_yl;             // previous fresh sample for the step estimate
  float buf[kVgBuf]; uint32_t bt;     // pending segment (consecutive fresh samples, ring) and its last sample time
  uint16_t bh, bn;                    // ring head (oldest) and count
  float g[kVgMaxLag + 1];             // model: gamma(k) incl. the quantization floor, running-max monotone (g[0] = 0)
  VgLong lg;                          // R22C long-horizon acquisition and model beyond K
};
struct VgWork { int16_t p[kVgWork]; float w[kVgWork]; uint8_t g[kVgWork]; uint16_t n; };   // contrast positions (samples), weights, window group
inline void vgLongPendClear(Variogram* v) {
  VgLong& L = v->lg;
  for (int i = 0; i < kVgLongN; ++i) { L.pen.s[i] = 0; L.pen.c[i] = 0; L.pen.h[i] = 0; }
  for (int k = 0; k <= kVgMaxLag; ++k) { L.ps[k] = 0; L.pc[k] = 0; }
  L.rh = L.plen = 0; L.bt = 0;
}
inline void vgReset(Variogram* v) {
  for (int k = 0; k <= kVgMaxLag; ++k) { v->s[k] = 0; v->c[k] = 0; v->g[k] = 0; }
  v->n = v->d = 0; v->segs = 0; v->K = 0; v->step = 0; v->yl = 0; v->have_yl = false; v->bt = 0; v->bh = v->bn = 0;
  VgLong& L = v->lg;
  for (int i = 0; i < kVgLongN; ++i) { L.com.s[i] = 0; L.com.c[i] = 0; L.com.h[i] = 0; }
  L.lsup = 0; L.nseg = 0; L.nl = 0; L.sup = 0; L.q2 = 0;
  for (int i = 0; i < kVgLongSegs; ++i) L.seg[i] = 0;
  vgLongPendClear(v);
}
// Every fresh sample of the run (also during drives): the smallest nonzero data step is the observed resolution.
inline void vgObserveStep(Variogram* v, float y) {
  if (!isfinite(y)) return;
  if (v->have_yl) { const float dy = fabsf(y - v->yl); if (dy >= kVgStepMin && (v->step == 0 || dy < v->step)) v->step = dy; }
  v->yl = y; v->have_yl = true;
}
inline void vgPendClear(Variogram* v) { v->bh = v->bn = 0; v->bt = 0; }
// Append one fresh quiet-candidate sample; a gap longer than 1.5 nominal periods starts a new pending segment (lags count samples).
inline void vgPendAdd(Variogram* v, uint32_t t, float y, float hz) {
  if (!isfinite(y)) return;
  if (v->bn > 0 && hz > 0 && (float)(int32_t)(t - v->bt) > 1500.0f / hz) vgPendClear(v);
  if (v->bn < kVgBuf) v->buf[(v->bh + v->bn++) % kVgBuf] = y;
  else { v->buf[v->bh] = y; v->bh = (uint16_t)((v->bh + 1) % kVgBuf); }
  v->bt = t;
}
// Keep only the newest m pending samples (the settle pair = previous window + current window).
inline void vgPendKeepLast(Variogram* v, uint16_t m) {
  if (m >= v->bn) return;
  v->bh = (uint16_t)((v->bh + (v->bn - m)) % kVgBuf); v->bn = m;
}
inline float vgPendAt(const Variogram& v, int i) { return v.buf[(v.bh + i) % kVgBuf]; }
// Commit the pending segment's within-segment pairs (lags <= K). The first commit fixes K = min(kVgMaxLag, n / 2).
inline void vgCommit(Variogram* v) {
  const int n = v->bn;
  if (n < 3) { vgPendClear(v); return; }
  if (v->K == 0) { int k = n / 2; if (k > kVgMaxLag) k = kVgMaxLag; v->K = (uint8_t)k; }
  for (int k = 1; k <= v->K && k < n; ++k)
    for (int i = 0; i + k < n; ++i) { const double e = (double)vgPendAt(*v, i + k) - vgPendAt(*v, i); v->s[k] += 0.5 * e * e; ++v->c[k]; }
  v->n += (uint32_t)n; v->d += (uint32_t)(n - 1); if (v->segs < 0xFFFF) ++v->segs;
  vgPendClear(v);
}

// R22C: one fresh sample of the current contiguous quiet acquisition segment. Every within-segment pair up to kVgHorMax
// lags is accumulated online (bounded memory); a gap longer than 1.5 nominal periods restarts the segment.
inline void vgLongAdd(Variogram* v, uint32_t t, float y, float hz) {
  if (!isfinite(y)) return;
  VgLong& L = v->lg;
  if (L.plen > 0 && hz > 0 && (float)(int32_t)(t - L.bt) > 1500.0f / hz) vgLongPendClear(v);
  const int stored = L.plen < kVgHorMax ? L.plen : kVgHorMax;
  for (int k = 1; k <= stored; ++k) {
    const float x = L.ring[(L.rh + stored - k) % kVgHorMax];
    const float e = y - x, se = 0.5f * e * e;
    if (k <= kVgMaxLag) { L.ps[k] += se; ++L.pc[k]; }
    else { const int i = vgLongIdx(k); L.pen.s[i] += se; ++L.pen.c[i]; L.pen.h[i] += (float)k; }
  }
  if (L.plen < kVgHorMax) L.ring[(L.rh + L.plen) % kVgHorMax] = y; else { L.ring[L.rh] = y; L.rh = (uint16_t)((L.rh + 1) % kVgHorMax); }
  if (L.plen < 0xFFFF) ++L.plen;
  L.bt = t;
}
// R22C: commit the current acquisition segment (all its pairs: short lags into the pooled short sums, long lags into the
// long sums), record its length and half-extent support.
inline void vgLongCommit(Variogram* v) {
  VgLong& L = v->lg;
  if (L.plen < 3) { vgLongPendClear(v); return; }
  if (v->K == 0) { int k = L.plen / 2; if (k > kVgMaxLag) k = kVgMaxLag; v->K = (uint8_t)k; }
  for (int k = 1; k <= kVgMaxLag; ++k) { v->s[k] += L.ps[k]; v->c[k] += L.pc[k]; }
  for (int i = 0; i < kVgLongN; ++i) { L.com.s[i] += L.pen.s[i]; L.com.c[i] += L.pen.c[i]; L.com.h[i] += L.pen.h[i]; }
  v->n += L.plen; v->d += (uint32_t)(L.plen - 1); if (v->segs < 0xFFFF) ++v->segs;
  const int half = L.plen / 2 < kVgHorMax ? L.plen / 2 : kVgHorMax;
  if (half > L.lsup) L.lsup = (uint16_t)half;
  if (L.nseg < kVgLongSegs) L.seg[L.nseg++] = L.plen;
  vgLongPendClear(v);
}
// R22C: disjoint horizon-length increments in the committed (and, if requested, pending) acquisition segments.
inline float vgReplicates(const Variogram& v, bool lpending, int H) {
  if (H < 1) return 0;
  float r = 0;
  for (int i = 0; i < v.lg.nseg; ++i) r += (float)((v.lg.seg[i] - 1) / H);
  if (lpending && v.lg.plen > 1) r += (float)((v.lg.plen - 1) / H);
  return r;
}

// Online accumulator of fresh (t ms, y mm) samples. Origins at the first sample keep float data well conditioned.
struct StatWin {
  uint16_t n = 0; uint32_t t0 = 0, tl = 0, gap = 0; float y0 = 0, yl = 0, mn = 0, mx = 0;
  double st = 0, sy = 0, stt = 0, sty = 0, syy = 0;   // t (s from t0), y (mm from y0)
  double dyy = 0, dtt = 0, dty = 0;                                           // successive differences
  void reset() { *this = StatWin(); }
  void add(uint32_t t, float y) {
    if (!isfinite(y)) return;
    if (n == 0) { t0 = t; y0 = y; mn = mx = y; }
    else {
      const uint32_t g = t - tl; if (g > gap) gap = g;
      const double dt = g * 0.001, dy = (double)y - yl; dyy += dy * dy; dtt += dt * dt; dty += dt * dy;
      mn = fminf(mn, y); mx = fmaxf(mx, y);
    }
    const double x = (double)(t - t0) * 0.001, v = (double)y - y0;
    st += x; sy += v; stt += x * x; sty += x * v; syy += v * v;
    if (n < 0xFFFFu) ++n;
    tl = t; yl = y;
  }
};
struct WinFit {
  bool ok = false; uint16_t n = 0;
  float mean = 0, t_mid = 0;   // mean at the time centroid t_mid (s from t0)
  float slope = 0, sd = 0, rho = 0, infl = 1, neff = 0, dur = 0, hz = 0, p2p = 0;
  float stt = 0;                // sum of squared centered times (s^2): slope SE = sd * sqrt(infl / stt)
};
// Least-squares line through the window; sd = detrended residual SD; rho = 1 - MSSD/(2 sd^2) from the detrended
// successive differences (von Neumann ratio relation; NIST e-Handbook 1.3.5.12 lag-1 autocorrelation).
inline bool fitWin(const StatWin& w, WinFit* f) {
  WinFit o; o.n = w.n;
  if (w.n < 3) { if (f) *f = o; return false; }
  const double n = w.n, mt = w.st / n, my = w.sy / n;
  const double Stt = w.stt - n * mt * mt, Sty = w.sty - n * mt * my, Syy = w.syy - n * my * my;
  if (!(Stt > 0)) { if (f) *f = o; return false; }
  const double b = Sty / Stt, rss = Syy - b * Sty, s2 = (rss > 0 ? rss : 0) / (n - 2);
  const double mssd = (w.dyy - 2 * b * w.dty + b * b * w.dtt) / (n - 1);
  double rho = s2 > 0 ? 1 - mssd / (2 * s2) : 0;
  rho = rho > 0 ? (rho < kStatRhoMax ? rho : kStatRhoMax) : 0;
  o.stt = (float)Stt;
  o.mean = (float)(w.y0 + my); o.t_mid = (float)mt; o.slope = (float)b; o.sd = (float)sqrt(s2); o.rho = (float)rho;
  o.infl = (float)((1 + rho) / (1 - rho)); o.neff = (float)(n / o.infl); o.dur = (float)((w.tl - w.t0) * 0.001);
  o.hz = o.dur > 0 ? (float)((n - 1) / o.dur) : 0; o.p2p = w.mx - w.mn;
  o.ok = isfinite(o.mean) && isfinite(o.slope) && isfinite(o.sd);
  if (f) *f = o;
  return o.ok;
}

// In-drive model of one rectangle after its identified delay L (x = t - t_window_origin, z = exp(-(t - t_edge - L)/tau)):
//   y = b0 + r x + c z          exact for a first-order lag of a constant-speed ramp PLUS a lagged start jump of any size
//   y = b0 + r x + c z + q x^2  the same with a quadratic term: q != 0 (t-test) = not a steady speed (deceleration,
//                               end stop, acceleration or a lag model that does not describe the data).
// Online Gram matrix of (1, x, z, x^2, y), packed upper triangle; no sample storage.
struct GramWin {
  uint16_t n = 0; uint32_t t0 = 0, ta = 0; float tau = 0; double g[15] = {0};
  void reset(uint32_t origin, uint32_t lag_start, float tau_s) { *this = GramWin(); t0 = origin; ta = lag_start; tau = tau_s; }
  void add(uint32_t t, float y) {
    if (!isfinite(y)) return;
    const double x = (double)(int32_t)(t - t0) * 0.001, dz = (double)(int32_t)(t - ta) * 0.001;
    const double z = tau > 0 ? exp(-dz / tau) : 0, v[5] = {1, x, z, x * x, (double)y};
    int k = 0;
    for (int i = 0; i < 5; ++i) for (int j = i; j < 5; ++j) g[k++] += v[i] * v[j];
    if (n < 0xFFFFu) ++n;
  }
  double at(int i, int j) const { if (i > j) { const int t = i; i = j; j = t; } return g[i * 5 - i * (i - 1) / 2 + (j - i)]; }
};
struct GramFit { bool ok = false; uint8_t k = 0; uint16_t n = 0; double b[4] = {0, 0, 0, 0}, se[4] = {0, 0, 0, 0}, s2 = 0; };
// Least squares on the regressor subset idx[0..k) of (1, x, z, x^2); SE = sqrt(s2_use * infl * (X'X)^-1_ii) with
// s2_use = max(residual variance, sd_floor^2) (the measured noise floor) and the AR(1) inflation of the noise model.
inline bool gramFit(const GramWin& w, const int* idx, int k, float infl, float sd_floor, GramFit* f) {
  GramFit o; o.k = (uint8_t)k; o.n = w.n;
  if (k < 1 || k > 4 || w.n <= (uint16_t)k) { if (f) *f = o; return false; }
  double a[4][9];   // [X'X | I] for Gauss-Jordan; b from X'y
  double xy[4];
  for (int i = 0; i < k; ++i) {
    for (int j = 0; j < k; ++j) a[i][j] = w.at(idx[i], idx[j]);
    for (int j = 0; j < k; ++j) a[i][4 + j] = i == j ? 1 : 0;
    xy[i] = w.at(idx[i], 4);
  }
  for (int c = 0; c < k; ++c) {
    int piv = c; for (int r = c + 1; r < k; ++r) if (fabs(a[r][c]) > fabs(a[piv][c])) piv = r;
    if (!(fabs(a[piv][c]) > 1e-12 * (1 + fabs(a[c][c])))) { if (f) *f = o; return false; }
    if (piv != c) for (int j = 0; j < 4 + k; ++j) { const double t = a[c][j]; a[c][j] = a[piv][j]; a[piv][j] = t; }
    const double d = a[c][c];
    for (int j = 0; j < 4 + k; ++j) a[c][j] /= d;
    for (int r = 0; r < k; ++r) if (r != c) { const double m = a[r][c]; if (m != 0) for (int j = 0; j < 4 + k; ++j) a[r][j] -= m * a[c][j]; }
  }
  double rss = w.at(4, 4);
  for (int i = 0; i < k; ++i) { double bi = 0; for (int j = 0; j < k; ++j) bi += a[i][4 + j] * xy[j]; o.b[i] = bi; }
  for (int i = 0; i < k; ++i) rss -= o.b[i] * xy[i];
  o.s2 = (rss > 0 ? rss : 0) / (double)(w.n - k);
  const double s2u = fmax(o.s2, (double)sd_floor * sd_floor) * (infl > 1 ? infl : 1);
  for (int i = 0; i < k; ++i) { const double v = a[i][4 + i]; o.se[i] = v > 0 ? sqrt(s2u * v) : INFINITY; }
  o.ok = true;
  if (f) *f = o;
  return true;
}

// The run's measured noise model. R22: from the latest quiet baseline/rebaseline window (AR(1)). R22B: when the run's
// variogram is available (vg), every variance below is the empirical-variogram value at the statistic's own horizon.
struct NoiseModel {
  bool valid = false; uint16_t n = 0;
  float sd = 0;        // detrended residual SD of the reference window incl. the quantization floor, mm (short-horizon)
  float rho = 0, infl = 1, hz = 0, df = 0, tcrit = 0;   // lag-1 autocorrelation, AR(1) inflation, sample rate, dof, t quantile
  float slope = 0, slope_se = 0, mean = 0, p2p = 0;
  // R22B variogram model. g points at the engine-private model table in the owner block (control task only; the console
  // reads the variogram through its own locked copy). sdv = sqrt(sill) is the long-run single-sample SD.
  bool vg = false; uint8_t K = 0; uint16_t segs = 0; float sdv = 0, infl_lr = 1, q = 0; const float* g = nullptr;
  const VgLong* L = nullptr;                    // R22C: the long-horizon model beyond K (null: none)
  uint16_t sup = 0;                             // R22C: lags the model supports (K without a long acquisition)
  float sdu() const { return vg ? sdv : sd; }   // single-sample decision SD
  float gam(int k) const {                      // variogram at lag k samples (AR(1) form without vg)
    if (k < 0) k = -k;
    if (k == 0) return 0;
    if (vg) {
      if (k <= K) return g[k];
      // R22C: beyond K the least concave majorant of the supported estimates, linearly interpolated between its points;
      // past the support the last value is held (screening only: every row decision first requires lag <= sup)
      if (!L || L->nl == 0) return g[K];
      if (k > L->sup) k = L->sup;   // past the support: held (screening only)
      int lo = 0, hi = L->nl - 1;   // first model point at or above k (k <= sup <= last point lag)
      while (lo < hi) { const int md = (lo + hi) / 2; if (L->hl[md] < (float)k) lo = md + 1; else hi = md; }
      const int j = lo;
      const float x0 = j == 0 ? (float)K : L->hl[j - 1], y0 = j == 0 ? g[K] : L->gl[j - 1];
      const float x1 = L->hl[j], y1 = L->gl[j];
      return x1 > x0 ? y0 + (y1 - y0) * ((float)k - x0) / (x1 - x0) : y1;
    }
    return sd * sd * (1 - powf(fminf(rho, kStatRhoMax), (float)k));
  }
  float gamS(int k) const {                     // R22C: the short-range model held at its plateau (the R22B model)
    if (k < 0) k = -k;
    if (k == 0) return 0;
    if (vg) return g[k <= K ? k : K];
    return gam(k);
  }
  // Variance of the mean of m consecutive fresh samples: sill - mean pair variogram (stationary); quantization floor.
  float varMean(int m) const {
    if (m < 1) m = 1;
    if (!vg) return sd * sd * ar1MeanVarFactor(rho, (float)m);
    // an absolute level is not a contrast: its variance uses the short-range model and its sill (R22B semantics)
    double s = 0; for (int k = 1; k < m; ++k) s += (double)(m - k) * gamS(k);
    const float v = (float)(gamS(K) - 2 * s / ((double)m * m));
    return fmaxf(v, q * q / 12);   // a level inside one data step keeps one common rounding error (not / m)
  }
  float seMean(float m) const { return sqrtf(varMean((int)floorf(m + 0.5f))); }
  // Variance of an OLS slope over m consecutive samples at hz (mm^2/s^2): -sum_ij w_i w_j gamma(|i-j|).
  float varSlope(int m) const {
    if (m < 3 || !(hz > 0)) return INFINITY;
    const double mid = 0.5 * (m - 1); double S = 0; for (int i = 0; i < m; ++i) S += (i - mid) * (i - mid);
    if (!vg) { const float w = (float)(m - 1) / hz; return sd * sd * infl * 12.0f / ((float)m * w * w); }
    double v = 0;
    for (int k = 1; k < m; ++k) { double c = 0; for (int i = 0; i + k < m; ++i) c += (i - mid) * (i + k - mid); v -= 2 * c * gam(k); }
    const double s2 = (double)hz * hz / (S * S);
    return fmaxf((float)(v * s2), (float)(q * q / 12 * hz * hz / S));
  }
  float seSlope(float w) const {
    const float m = hz * w + 1; if (!(m >= 3) || !(w > 0)) return INFINITY;
    if (!vg) return sd * sqrtf(infl * 12.0f / (m * w * w));
    return sqrtf(varSlope((int)floorf(m)));
  }
  // Single-sample decision-level noise bound (replaces the peak-to-peak sample range as the noise unit).
  float unit() const { return tcrit * sdu(); }
};
inline bool noiseFrom(const WinFit& f, NoiseModel* m) {
  NoiseModel o;
  if (f.ok && f.n >= 3) {
    o.n = f.n; o.rho = f.rho; o.infl = f.infl; o.hz = f.hz; o.mean = f.mean; o.slope = f.slope; o.p2p = f.p2p;
    o.sd = sqrtf(f.sd * f.sd + kGaugeQuantMm * kGaugeQuantMm / 12);
    o.df = f.neff - 2; o.tcrit = tQuantile(kStatZAlpha, o.df);
    const float w = f.dur; o.slope_se = (w > 0 && o.hz > 0) ? o.seSlope(w) : INFINITY;
    o.valid = isfinite(o.tcrit) && o.sd > 0 && o.hz > 0 && isfinite(o.slope_se);
  }
  if (m) *m = o;
  return o.valid;
}
// R22B: derive the variogram model (committed segments, plus the pending segment when `pending`) into v->g and m:
// gamma(k) = max(empirical, q^2/12) with q = max(BMP280 resolution, smallest observed data step) (independent rounding),
// made monotone non-decreasing (running maximum: conservative for every mean-difference contrast); sill = gamma(K);
// long-run inflation 1 + 2 sum (1 - k/(K+1)) rho_k (Bartlett weights, rho_k = 1 - gamma(k)/sill); dof = within-segment
// successive differences / long-run inflation. The reference window's own sd/rho/slope stay in m as diagnostics, and
// m->sd keeps the observed-resolution floor. Returns m->vg.
inline bool vgModelInto2(Variogram* v, bool pending, bool lpending, NoiseModel* m);
inline bool vgModelInto(Variogram* v, bool pending, NoiseModel* m) { return vgModelInto2(v, pending, false, m); }
// R22C: lpending also scores the current (pending) acquisition segment. Beyond K: exact lags K+1..32 and long entries with
// at least kVgMinPairs pairs whose (mean) lag lies within the half-extent support form points; the model there is the least
// concave nondecreasing majorant anchored at (K, gamma(K)) of the drift-reduced points (and the short model, its sill and
// long-run inflation are the drift-reduced ones too; identical to R22B while q = 0).
inline bool vgModelInto2(Variogram* v, bool pending, bool lpending, NoiseModel* m) {
  int K = v->K;
  if (K == 0 && pending) { K = v->bn / 2; if (K > kVgMaxLag) K = kVgMaxLag; }
  const float q = fmaxf(kGaugeQuantMm, v->step), qf = q * q / 12;
  m->q = q; m->sd = sqrtf(fmaxf(m->sd * m->sd, qf));
  m->vg = false; m->g = v->g; m->K = (uint8_t)(K > 0 ? K : 0);
  m->segs = (uint16_t)(v->segs + (pending && v->bn >= 3 ? 1 : 0) + (lpending && v->lg.plen >= 3 ? 1 : 0));
  m->L = nullptr; m->sup = (uint16_t)(K > 0 ? K : 0);
  if (K < 2) return false;
  double d = v->d; if (pending && v->bn >= 3) d += v->bn - 1;
  VgLong& L = v->lg;
  const bool lp = lpending && L.plen >= 3;   // R22C: the pending acquisition segment's short-lag pairs join the short model
  // raw short-lag estimates e_k with the observed-resolution floor (an empty lag repeats the previous one)
  float e[kVgMaxLag + 1]; e[0] = 0;
  for (int k = 1; k <= K; ++k) {
    double s = v->s[k], c = v->c[k];
    if (lp) { s += L.ps[k]; c += L.pc[k]; }
    if (pending) for (int i = 0; i + k < v->bn; ++i) { const double x = (double)vgPendAt(*v, i + k) - vgPendAt(*v, i); s += 0.5 * x * x; c += 1; }
    e[k] = c > 0 ? fmaxf((float)(s / c), qf) : e[k - 1];
  }
  float gK = 0; for (int k = 1; k <= K; ++k) gK = fmaxf(gK, e[k]);   // the R22B sill (running maximum at K)
  // R22C tail beyond K (pending acquisition included on request); short-model dof include the pending segment's differences
  if (lp) d += L.plen - 1;
  int sup = L.lsup; if (lp) { const int h = L.plen / 2 < kVgHorMax ? L.plen / 2 : kVgHorMax; if (h > sup) sup = h; }
  int n = 0;
  for (int k = K + 1; k <= kVgMaxLag && k <= sup; ++k) {
    double s = v->s[k], c = v->c[k]; if (lp) { s += L.ps[k]; c += L.pc[k]; }
    if (c < kVgMinPairs) continue;
    L.hl[n] = (float)k; L.gl[n++] = fmaxf((float)(s / c), qf);
  }
  for (int i = 0; i < kVgLongN; ++i) {
    double s = L.com.s[i], c = L.com.c[i], h = L.com.h[i]; if (lp) { s += L.pen.s[i]; c += L.pen.c[i]; h += L.pen.h[i]; }
    if (c < kVgMinPairs) continue;
    const float lag = (float)(h / c); if (lag > (float)sup) continue;
    L.hl[n] = lag; L.gl[n++] = fmaxf((float)(s / c), qf);
  }
  // Drift reduction (IRF-1): a deterministic linear trend b adds b^2 h^2 / 2 to the raw variogram at EVERY lag. Every decision
  // statistic annihilates constants and linear trends, so any q h^2 term cancels exactly in all of them (Matheron 1973:
  // generalized covariances of order 1 are defined up to an even polynomial of degree 2). The model is therefore the
  // drift-reduced phi(h) = e(h) - q h^2 / 2 at every lag; q only decides what the validity corrections (floor, running
  // maximum, concave majorant) act on, and they then act at the noise scale instead of on a dominant quadratic. q is the
  // largest value whose reduced long estimates still have a NONDECREASING least concave majorant from the anchor:
  // q* = max(0, min_j 2 (e_n - e_j) / (h_n^2 - h_j^2)) over the anchor (K, R22B sill) and the earlier points (the majorant's
  // last edge is the smallest secant to the last point). A drift is removed; wander whose variogram is already concave (a
  // random walk) keeps its contrast variances; without a long acquisition q = 0 and the model is exactly R22B's.
  float q2 = 0;
  if (n > 0) {
    const float hn = L.hl[n - 1], en = L.gl[n - 1];
    float qm = hn > (float)K ? 2 * (en - gK) / (hn * hn - (float)K * (float)K) : 0;
    for (int j = 0; j < n - 1; ++j) { const float dh = hn * hn - L.hl[j] * L.hl[j]; if (dh > 0) qm = fminf(qm, 2 * (en - L.gl[j]) / dh); }
    q2 = qm > 0 && isfinite(qm) ? qm : 0;
  }
  L.q2 = q2;
  // short model: the R22B running maximum of the (drift-reduced, floored) estimates
  v->g[0] = 0; float run = 0;
  for (int k = 1; k <= K; ++k) { run = fmaxf(run, fmaxf(e[k] - 0.5f * q2 * (float)k * (float)k, qf)); v->g[k] = run; }
  for (int k = K + 1; k <= kVgMaxLag; ++k) v->g[k] = run;
  const float sill = v->g[K];
  double infl = 1; for (int k = 1; k <= K; ++k) infl += 2.0 * (1.0 - (double)k / (K + 1)) * (1.0 - v->g[k] / sill);
  m->sdv = sqrtf(sill); m->infl_lr = (float)infl;
  for (int i = 0; i < n; ++i) L.gl[i] = fmaxf(L.gl[i] - 0.5f * q2 * L.hl[i] * L.hl[i], qf);
  // least concave majorant through the anchor (K, sill): upper hull over the points, evaluated back at each point lag
  if (n > 0) {
    uint8_t hull[kVgTailN + 1]; int hn = 0;   // indices into the points; -1 (anchor) encoded as 255
    auto X = [&](uint8_t i) { return i == 255 ? (float)K : L.hl[i]; };
    auto Y = [&](uint8_t i) { return i == 255 ? sill : L.gl[i]; };
    hull[hn++] = 255;
    for (int i = 0; i < n; ++i) {
      while (hn >= 2) {
        const uint8_t a = hull[hn - 2], b = hull[hn - 1];
        if ((Y(b) - Y(a)) * (L.hl[i] - X(a)) <= (L.gl[i] - Y(a)) * (X(b) - X(a))) --hn; else break;
      }
      hull[hn++] = (uint8_t)i;
    }
    int h = 0;
    for (int i = 0; i < n; ++i) {
      while (h + 1 < hn && X(hull[h + 1]) < L.hl[i]) ++h;
      const uint8_t a = hull[h], b = hull[h + 1 < hn ? h + 1 : h];
      const float xa = X(a), xb = X(b);
      const float lcm = xb > xa ? Y(a) + (Y(b) - Y(a)) * (L.hl[i] - xa) / (xb - xa) : Y(b);
      if (lcm > L.gl[i]) L.gl[i] = lcm;
    }
    if (L.gl[0] < sill) L.gl[0] = sill;   // nondecreasing from the anchor
    for (int i = 1; i < n; ++i) if (L.gl[i] < L.gl[i - 1]) L.gl[i] = L.gl[i - 1];
  }
  L.nl = (uint8_t)n; L.sup = (uint16_t)(n > 0 ? (sup < (int)L.hl[n - 1] ? sup : (int)L.hl[n - 1]) : K);
  m->L = &L; m->sup = L.sup;
  const float df = (float)(d / infl), t = tQuantile(kStatZAlpha, df);
  if (!(sill > 0) || !isfinite(t)) return false;
  m->df = df; m->tcrit = t; m->vg = true;
  return true;
}
// ---- contrasts (R22B): variance of sum_i w_i y(p_i) with sum w = 0 is -sum_ij w_i w_j gamma(|p_i - p_j|). Rounding floor:
// independent rounding q^2/12 sum w^2 PLUS one common rounding error per window (a level that stays inside one data step
// keeps the same rounding error): q^2/12 sum_windows (net window weight)^2. One entry per sample (window terms are merged).
inline void vwClear(VgWork* w) { w->n = 0; }
inline bool vwPush(VgWork* w, int p, float c, uint8_t grp) { if (w->n >= kVgWork) return false; w->p[w->n] = (int16_t)p; w->w[w->n] = c; w->g[w->n++] = grp; return true; }
inline float vwVar(const VgWork& w, const NoiseModel& m) {
  double v = 0, s2 = 0, gs[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  for (int i = 0; i < w.n; ++i) {
    s2 += (double)w.w[i] * w.w[i]; gs[w.g[i] & 7] += w.w[i];
    for (int j = 0; j < i; ++j) v -= 2.0 * w.w[i] * w.w[j] * m.gam(w.p[i] - w.p[j]);
  }
  double c2 = 0; for (int k = 0; k < 8; ++k) c2 += gs[k] * gs[k];
  return fmaxf((float)v, (float)(m.q * m.q / 12 * (s2 + c2)));
}
// R22C: the contrast variance under the supported model (V) and under the short-range plateau model (Vs), one pass; the
// largest lag the contrast spans is returned in *span (it must lie within the model support for a decision).
inline void vwVar2(const VgWork& w, const NoiseModel& m, float* V, float* Vs, int* span) {
  double v = 0, vs = 0, s2 = 0, gs[8] = {0, 0, 0, 0, 0, 0, 0, 0}; int lo = 0x7FFF, hi = -0x7FFF;
  for (int i = 0; i < w.n; ++i) {
    s2 += (double)w.w[i] * w.w[i]; gs[w.g[i] & 7] += w.w[i];
    if (w.p[i] < lo) lo = w.p[i];
    if (w.p[i] > hi) hi = w.p[i];
    for (int j = 0; j < i; ++j) { const int k = w.p[i] - w.p[j]; const double c = 2.0 * w.w[i] * w.w[j]; v -= c * m.gam(k); vs -= c * m.gamS(k); }
  }
  double c2 = 0; for (int k = 0; k < 8; ++k) c2 += gs[k] * gs[k];
  const float fl = (float)(m.q * m.q / 12 * (s2 + c2));
  *V = fmaxf((float)v, fl); *Vs = fmaxf((float)vs, fl); if (span) *span = hi >= lo ? hi - lo : 0;
}
// R22C: Welch-Satterthwaite dof of a variance that is a short-range part Vs (dof nus) plus a long-horizon excess V - Vs
// (dof nul, the disjoint horizon-length increments that estimated it).
// Never above nus: the short-range part and the excess come from the same quiet data, so the excess never adds dof.
inline float satterthwaiteNu(float V, float Vs, float nus, float nul) {
  if (!(V > Vs)) return nus;
  if (!(nul > 0)) return 0;
  const float dl = V - Vs, nu = V * V / (Vs * Vs / nus + dl * dl / nul);
  return nu < nus ? nu : nus;
}
// One window of n consecutive samples from position p0: weight a/n (mean part) + b x OLS-slope weight (per second).
inline bool vwWindow(VgWork* w, int p0, int n, float hz, float a, float b, uint8_t grp) {
  if (n < 1 || (b != 0 && (n < 3 || !(hz > 0)))) return false;
  const double mid = 0.5 * (n - 1); double S = 0; for (int i = 0; i < n; ++i) S += (i - mid) * (i - mid);
  for (int i = 0; i < n; ++i) if (!vwPush(w, p0 + i, (float)(a / n + (b != 0 ? b * (i - mid) * hz / S : 0.0)), grp)) return false;
  return true;
}
// E[residual variance] of a straight-line fit to n consecutive samples under the model: sum_{j!=k} H_jk gamma / (n - 2).
inline float vgExpLineS2(const NoiseModel& m, int n) {
  if (n < 3) return 0;
  const double mid = 0.5 * (n - 1); double S = 0; for (int i = 0; i < n; ++i) S += (i - mid) * (i - mid);
  double e = 0;
  for (int j = 0; j < n; ++j) for (int k = 0; k < j; ++k) e += 2.0 * m.gam(j - k) * (1.0 / n + (j - mid) * (k - mid) / S);
  return (float)(e / (n - 2));
}
// In-drive least squares on the planned uniform grid x_j = j/hz (s), z_j = exp(-(x_j + tau)/tau) (window one lag constant
// after the delayed edge), regressors idx (0:1, 1:x, 2:z, 3:x^2). Pushes the weights of coefficient ci at positions p0+j and
// returns E[residual variance] under the model (the local-ratio reference). False when the grid is singular.
inline bool vwRegCoef(VgWork* w, const NoiseModel& m, int p0, int n, float hz, float tau, const int* idx, int k, int ci, float scale, uint8_t grp, float* es2) {
  if (k < 1 || k > 4 || n <= k || !(hz > 0)) return false;
  auto reg = [&](int j, int r) -> double {
    const double x = (double)j / hz;
    switch (idx[r]) { case 0: return 1.0; case 1: return x; case 2: return tau > 0 ? exp(-(x + tau) / tau) : 0.0; default: return x * x; }
  };
  double a[4][8];
  for (int r = 0; r < k; ++r) for (int c = 0; c < k; ++c) { double s = 0; for (int j = 0; j < n; ++j) s += reg(j, r) * reg(j, c); a[r][c] = s; a[r][4 + c] = r == c ? 1 : 0; }
  for (int c = 0; c < k; ++c) {
    int piv = c; for (int r = c + 1; r < k; ++r) if (fabs(a[r][c]) > fabs(a[piv][c])) piv = r;
    if (!(fabs(a[piv][c]) > 1e-12 * (1 + fabs(a[c][c])))) return false;
    if (piv != c) for (int j = 0; j < 8; ++j) { const double t = a[c][j]; a[c][j] = a[piv][j]; a[piv][j] = t; }
    const double dv = a[c][c]; for (int j = 0; j < 8; ++j) a[c][j] /= dv;
    for (int r = 0; r < k; ++r) if (r != c) { const double f = a[r][c]; if (f != 0) for (int j = 0; j < 8; ++j) a[r][j] -= f * a[c][j]; }
  }
  for (int j = 0; j < n; ++j) { double c = 0; for (int r = 0; r < k; ++r) c += a[ci][4 + r] * reg(j, r); if (!vwPush(w, p0 + j, (float)(scale * c), grp)) return false; }
  if (es2) {
    double e = 0;
    for (int l = 0; l < n; ++l) {
      double al[4]; for (int r = 0; r < k; ++r) { al[r] = 0; for (int c = 0; c < k; ++c) al[r] += a[r][4 + c] * reg(l, c); }
      for (int j = 0; j < l; ++j) { double h = 0; for (int r = 0; r < k; ++r) h += reg(j, r) * al[r]; e += 2.0 * h * m.gam(l - j); }
    }
    *es2 = (float)(e / (n - k));
  }
  return true;
}
// A quiet reference window is admitted when its noise model is estimable (enough effective samples) and its drift
// is not significant at the decision level.
inline bool quietWindow(const NoiseModel& m) { return m.valid && fabsf(m.slope) <= m.tcrit * m.slope_se; }

// ---------------------------------------------------------------- rate probes and the per-direction amplitude bracket
// One rectangle at PWM offset u (us from neutral) in direction d (0 open, 1 close): delivered time T, the sustained
// in-drive slope s_in, the pre-drive slope s_pre and level of the settled pair before the drive, the settled pair after it.
enum RateClass : uint8_t { kRcPending = 0, kRcMove, kRcStall, kRcReverse, kRcCurved, kRcShort, kRcRoom, kRcDisturbed,
                           kRcUnsupported };   // R22C: a decision contrast spans more lags than the quiet data support (not judged; repeated)
struct RateRow {
  uint32_t t = 0; uint8_t dir = 0, cls = 0, flags = 0; uint16_t u = 0, req_ms = 0, deliv_ms = 0, n_in = 0;
  float pre = 0, post = 0, se_lvl = 0;          // settled levels (mm) and the larger SE of the two level means
  float s_in = 0, s_pre = 0, se_r = 0, r = 0;   // mm/s: in-drive slope, pre-drive slope, SE of r, r = sign*(s_in - s_pre)
  float curv = 0, curv_se = 0;                  // in-drive quadratic term and SE (consistency)
  float a = 0, j = 0, se_j = 0;                 // signed raw settled response sign*(post-pre), start jump J = ad - r*T, SE(J)
  // R22B: the pre-drive slope SE of the settled pair BEFORE the drive (kept with the row), the drift-adjusted settled
  // response ad = sign*((post - pre) - s_pre*(c_post - c_pre)) and its SE, the drift change dd = s_post - s_pre and its SE
  // (exact cross-window variogram contrasts), the decision quantile and the local residual ratio used.
  float se_pre = 0, ad = 0, se_a = 0, dd = 0, se_d = 0, tq = 0, kap = 1;
  // R22B: in-drive residual variance / its variogram expectation and that ratio's upper chi-square quantile (goodness of fit)
  float kin = 1, kinq = 0;
  // R22C: the largest lag (samples) the row's contrasts span, the variogram support (lags) at its close, and the
  // Welch-Satterthwaite dof of the rate, settled-response and drift-change contrasts. se_r/se_a/se_d/curv_se/se_j are
  // DECISION-SCALE SEs: the exact contrast SE x t(nu_contrast) / tq, so every decision is still "|x| > tq x se".
  uint16_t hor = 0, sup = 0; float nu_r = 0, nu_a = 0, nu_d = 0;
  uint16_t on_ms = 0;   // R22C: the latest motion onset the in-drive data allow (ms after the delayed edge); the rate window starts tau later
  uint8_t trig = 0;   // R22C: TuneDetailStat of the statistic that decided the class (engine-side, for the refusal detail)
};
// R22C (F5): what a refusal detail a +- b is. Rate and drift change mm/s, settled response mm, curvature mm/s^2;
// ratio / pooled z / lack of fit: a is the statistic and b its decision quantile.
// kDsPrec: a = design SE of the rate at the protective drive cap, b = the SE the planned resolution needs (mm/s).
// R22E kDsPlateau (with why = kRfRoom): a = settled level where the open response ended twice, b = the requested target (mm).
enum TuneDetailStat : uint8_t { kDsRate = 0, kDsResp, kDsDrift, kDsCurv, kDsRatio, kDsZ, kDsLof, kDsPrec, kDsPlateau };
enum RateRowFlag : uint8_t { kRfwRoom = 1, kRfwGoal = 2, kRfwTrip = 4 };
struct RateAmp { uint16_t u = 0; uint8_t cls = 0; float r = 0, se_r = 0, j = 0, se_j = 0, curv = 0, curv_se = 0; };   // R22C: curvature kept
struct RateDir {
  uint8_t n = 0; RateAmp amp[kRateMaxAmps];
  uint16_t u_stall = 0, u_move = 0, u_next = 0;   // bracket and the next amplitude under test (0 = none)
  bool done = false; uint8_t fail = 0;
  uint8_t qneg = 0; bool nomove = false;          // R22J: quality-negative rows recorded; no detectable rate at the largest offset
  bool budget = false;                            // R22B: finished at the drive-count / drive-time / time budget boundary
  float r_hi = 0, se_hi = 0;                      // measured sustained rate at u_hi (reference scale)
  float k = 0, se_k = 0, k_up = 0, u0 = 0, se_u0 = 0, u0_low = 0;   // synthesis per direction
  float birge = 1;                                // R22B: sqrt(chi2/dof) of the speed line when > 1 (scales se_k, se_u0)
  // R22C model domain: pooled (Stouffer) z of the moving rows' in-drive curvature, chi2/dof of the speed line and its upper
  // quantile at alpha (0 when the line has no residual dof)
  float cz = 0, lof = 0, lofq = 0;
};
enum RateFail : uint8_t { kRfOk = 0, kRfNoMoveAtMax, kRfReverse, kRfCurved, kRfDirection, kRfTooFew, kRfSlope, kRfRange, kRfRoom, kRfBudget, kRfShort, kRfDisturbed,
                         kRfInconsistent,   // R22B: drift change across a rectangle; line contradicts the measured stall/move bracket
                         kRfMisfit,         // R22C: the moving rates contradict the straight speed line (chi-square lack of fit)
                         kRfNoise };        // R22C: even the longest allowed rectangle cannot reach the planned rate resolution
struct RateIdentDiag {   // read-only evidence of the identification (also used by synthesis)
  RateDir d[2];
  float theta = 0, tc = 0, gain = 0; uint8_t stage = 0;   // stage: 0 ok else RateFail code of the first failing direction
  float start[2] = {0, 0};                                // synthesized start offsets (us) before integer truncation
};

// Classify one completed rectangle from measured operands. u_hi rows must move; every class is a measured statement.
// R22B order: a drift change across the rectangle (the pressure trend after it differs from the trend before it beyond
// t x its exact contrast SE) means an uncommanded change of the measured system during the rectangle: no rate taken from
// it is trusted (disturbed). Reverse uses the DRIFT-ADJUSTED settled response and the drift-subtracted sustained rate.
inline uint8_t classifyRow(RateRow* r, float tcrit) {
  r->tq = tcrit; r->trig = kDsRate;
  if (r->flags & kRfwTrip) return r->cls = kRcShort;
  if (!(r->se_r > 0) || !isfinite(r->r) || r->n_in < 3) return r->cls = kRcShort;
  if (isfinite(r->se_d) && r->se_d > 0 && fabsf(r->dd) > tcrit * r->se_d) { r->trig = kDsDrift; return r->cls = kRcDisturbed; }
  if (isfinite(r->se_a) && r->se_a > 0 && r->ad < -tcrit * r->se_a) { r->trig = kDsResp; return r->cls = kRcReverse; }   // settled pressure moved against the drive
  if (r->r < -tcrit * r->se_r) return r->cls = kRcReverse;                 // sustained rate against the drive
  if (isfinite(r->curv_se) && r->curv_se > 0 && fabsf(r->curv) > tcrit * r->curv_se) { r->trig = kDsCurv; return r->cls = kRcCurved; }  // not a steady speed
  if (r->kinq > 0 && r->kin > r->kinq) { r->trig = kDsRatio; return r->cls = kRcCurved; }   // R22B: in-drive residuals inconsistent with the measured noise
  return r->cls = (r->r > tcrit * r->se_r) ? kRcMove : kRcStall;
}
// Record a classified amplitude and choose the next one: bisection of [u_stall, u_move]; stop when the onset is
// localized within the rate resolution (r(u_move) <= r_hi/kQ) or the bracket is 1 us wide; then validate line residual dof.
// R22C: an unsupported row is not a measurement of the amplitude: nothing is recorded and the same amplitude is next.
inline void rateAdvance(RateDir* d, const RateRow& r, uint16_t u_hi) {
  if (d->done) return;
  if (r.cls != kRcMove && r.cls != kRcStall) {
    if (r.cls != kRcUnsupported && d->qneg < 0xFF) ++d->qneg;
    d->u_next=r.u; // Engine's measured condition/exposure invariant admits a useful new input or ends this direction.
    return;
  }
  if (d->n < kRateMaxAmps) { RateAmp& a = d->amp[d->n++]; a.u = r.u; a.cls = r.cls; a.r = r.r; a.se_r = r.se_r; a.j = r.j; a.se_j = r.se_j; a.curv = r.curv; a.curv_se = r.curv_se; }
  if (r.u == u_hi) {
    // R22J (was kRfNoMoveAtMax refusal): no detectable sustained rate at the largest offset ends THIS direction with a warning
    if (r.cls != kRcMove) { d->nomove = true; d->done = true; d->u_next = 0; return; }
    d->r_hi = r.r; d->se_hi = r.se_r; d->u_move = u_hi;
  } else if (r.cls == kRcMove) { if (r.u < d->u_move) d->u_move = r.u; }
  else if (r.u > d->u_stall) d->u_stall = r.u;
  bool onset = false;   // R22C: localized by ANY recorded moving amplitude (a later linearity-check row does not undo it)
  for (int i = 0; i < d->n; ++i) if (d->amp[i].cls == kRcMove && d->amp[i].u < u_hi && d->amp[i].r <= d->r_hi / kStatKq) onset = true;
  const uint16_t mid = (uint16_t)((d->u_stall + d->u_move) / 2);
  if (onset || d->u_move - d->u_stall <= 1 || mid <= d->u_stall || mid >= d->u_move) {
    // R22C: the straight speed line must be testable: the bisection points sit near the onset, so while the line has fewer than
    // two residual dof (4 moving amplitudes) the next amplitude is the midpoint of the widest gap between moving amplitudes (a
    // linearity check where a curved line deviates most); rateDirModel refuses a line with no residual dof
    uint16_t m[kRateMaxAmps]; int nm = 0;
    for (int i = 0; i < d->n; ++i) if (d->amp[i].cls == kRcMove) { int j = nm++; while (j > 0 && m[j - 1] > d->amp[i].u) { m[j] = m[j - 1]; --j; } m[j] = d->amp[i].u; }
    uint16_t best = 0, gap = 1;
    for (int i = 0; i + 1 < nm; ++i) if (m[i + 1] - m[i] > gap) { gap = (uint16_t)(m[i + 1] - m[i]); best = (uint16_t)((m[i] + m[i + 1]) / 2); }
    if (nm < 4 && gap >= 2) { d->u_next = best; return; }
    d->done = true; d->u_next = 0; return;
  }
  d->u_next = mid;
}
// Exact design SE of the sustained-rate coefficient for an in-drive window of w seconds that starts one lag constant
// after the delayed edge, sampled at the measured rate, under the model (1, x, exp(-(t-edge-delay)/tau)): the
// (X'X)^-1 of the planned sample grid scaled by the measured noise (sd, AR(1) inflation). Deterministic, O(w*hz).
// R22B: PLANNING only -- with the run's variogram the variance is the long-run single-sample variance (sdv^2 x the
// empirical long-run inflation, conservative for these windows); every decision uses the exact contrast at close.
inline float rateDesignSe(const NoiseModel& m, float tau_s, float w) {
  if (!(m.hz > 0) || !(w > 0) || !isfinite(w)) return INFINITY;
  const int n = (int)floorf(w * m.hz) + 1;
  if (n < 6) return INFINITY;
  if (n > 2000) return 0;
  // float Gram of (1, x, z) on the planned grid (bounded values: x <= 3 s, 0 < z <= 1), closed-form 3x3 inverse
  float s1 = 0, sx = 0, sz = 0, sxx = 0, sxz = 0, szz = 0;
  const bool zon = tau_s > 0;
  for (int i = 0; i < n; ++i) {
    const float x = (float)i / m.hz, z = zon ? expf(-(x + tau_s) / tau_s) : 0;
    s1 += 1; sx += x; sz += z; sxx += x * x; sxz += x * z; szz += z * z;
  }
  const float var = m.vg ? m.sdv * m.sdv * fmaxf(m.infl_lr, 1.0f) : m.sd * m.sd * (m.infl > 1 ? m.infl : 1);
  if (!zon) { const float d = s1 * sxx - sx * sx; return d > 0 ? sqrtf(var * s1 / d) : INFINITY; }
  // inverse element (1,1) of [[s1,sx,sz],[sx,sxx,sxz],[sz,sxz,szz]] = (s1 szz - sz^2) / det
  const float det = s1 * (sxx * szz - sxz * sxz) - sx * (sx * szz - sxz * sz) + sz * (sx * sxz - sxx * sz);
  const float c11 = s1 * szz - sz * sz;
  if (!(det > 1e-12f * s1 * sxx * fmaxf(szz, 1e-6f)) || !(c11 > 0)) { const float d = s1 * sxx - sx * sx; return d > 0 ? sqrtf(var * s1 / d) : INFINITY; }
  return sqrtf(var * c11 / det);
}
// R22C motion onset of one rectangle. Buffered in-drive samples (x = s after the delayed command edge t_l) are modelled as
//   y - s_pre x = b0 + c exp(-x / tau) + r R(x - x_on),   R(u) = u - tau (1 - exp(-u / tau)) for u > 0, else 0
// (the pre-drive trend; the lagged response of an instantaneous start / slip jump at the edge; a lagged ramp from the motion
// onset x_on >= 0 -- dead travel such as backlash delays it by slack / speed, which grows as the offset nears the dead zone).
// The residual sum of squares is profiled over x_on on the sample grid (candidate 0 = the identified delay) and the LATEST
// onset inside the decision-level profile interval (RSS within thr of the minimum) is returned, so the rate window that starts
// one lag constant later contains no dead travel the data cannot exclude: an onset the data place at the delay costs
// precision, never bias. Every candidate leaves at least min_n samples from x_on + tau on. Returns -1 when no candidate does.
static const int kRateInCap = 96;   // buffered in-drive samples per rectangle (3 s drive cap + delay at the ~19 Hz gauge)
struct RateInBuf { uint32_t t[kRateInCap]; float y[kRateInCap]; float z[kRateInCap]; uint8_t n; };   // z: exp(-x / tau), set at the close
// Single precision (the ESP32 FPU) with exp(-x / tau) evaluated once per sample: a lagged ramp from x_on has
// R = (x - x_on) - tau (1 - z(x) / z(x_on)), so no exponential is evaluated per (sample, candidate). Cost O(candidates x n).
inline float rateOnsetLatest(RateInBuf& b, uint32_t t_l, float tau, float s_pre, float thr, int min_n) {
  const int n = b.n < kRateInCap ? b.n : kRateInCap;
  const bool lag = tau > 0;
  for (int i = 0; i < n; ++i) { const float x = (float)(int32_t)(b.t[i] - t_l) * 0.001f; b.z[i] = lag ? expf(-(x > 0 ? x : 0) / tau) : 0; }
  float rss[kRateInCap]; int nc = 0; float best = INFINITY, prev = -1;
  for (int k = 0; k < n; ++k) {
    const float xk = (float)(int32_t)(b.t[k] - t_l) * 0.001f, xon = k == 0 ? 0 : (xk > 0 ? xk : 0);   // candidate 0: the planned onset
    if (nc > 0 && xon <= prev) { rss[k] = INFINITY; continue; }
    int after = 0; for (int i = 0; i < n; ++i) if ((float)(int32_t)(b.t[i] - t_l) * 0.001f >= xon + (lag ? tau : 0)) ++after;
    if (after < min_n) { for (int j = k; j < n; ++j) rss[j] = INFINITY; break; }
    const float zon = lag ? expf(-xon / tau) : 1;
    float A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, v[3] = {0, 0, 0}; const int p = lag ? 3 : 2;
    for (int i = 0; i < n; ++i) {
      const float x = (float)(int32_t)(b.t[i] - t_l) * 0.001f, u = x - xon;
      const float R = u > 0 ? (lag ? u - tau * (1 - b.z[i] / zon) : u) : 0;
      const float f[3] = {1, lag ? b.z[i] : R, R};
      const float yi = b.y[i] - s_pre * x;
      for (int a = 0; a < p; ++a) { v[a] += f[a] * yi; for (int c = 0; c < p; ++c) A[a][c] += f[a] * f[c]; }
    }
    // Gaussian elimination with partial pivoting on the p x p normal equations
    bool ok = true; float sol[3] = {0, 0, 0};
    for (int c = 0; c < p && ok; ++c) {
      int piv = c; for (int r = c + 1; r < p; ++r) if (fabsf(A[r][c]) > fabsf(A[piv][c])) piv = r;
      if (!(fabsf(A[piv][c]) > 1e-9f)) { ok = false; break; }
      if (piv != c) { for (int j = 0; j < p; ++j) { const float t0 = A[c][j]; A[c][j] = A[piv][j]; A[piv][j] = t0; } const float t1 = v[c]; v[c] = v[piv]; v[piv] = t1; }
      for (int r = c + 1; r < p; ++r) { const float m = A[r][c] / A[c][c]; for (int j = c; j < p; ++j) A[r][j] -= m * A[c][j]; v[r] -= m * v[c]; }
    }
    if (!ok) { rss[k] = INFINITY; continue; }
    for (int c = p - 1; c >= 0; --c) { float s = v[c]; for (int j = c + 1; j < p; ++j) s -= A[c][j] * sol[j]; sol[c] = s / A[c][c]; }
    float res = 0;
    for (int i = 0; i < n; ++i) {
      const float x = (float)(int32_t)(b.t[i] - t_l) * 0.001f, u = x - xon;
      const float R = u > 0 ? (lag ? u - tau * (1 - b.z[i] / zon) : u) : 0;
      const float f[3] = {1, lag ? b.z[i] : R, R};
      float e = b.y[i] - s_pre * x; for (int a = 0; a < p; ++a) e -= sol[a] * f[a];
      res += e * e;
    }
    rss[k] = res; prev = xon; ++nc; if (res < best) best = res;
  }
  if (nc == 0) return -1;
  float late = 0;
  for (int k = 0; k < n; ++k) {
    if (!(rss[k] <= best + thr)) continue;
    const float xk = (float)(int32_t)(b.t[k] - t_l) * 0.001f, xon = k == 0 ? 0 : (xk > 0 ? xk : 0);
    if (xon > late) late = xon;
  }
  return late;
}
// Planned rectangle duration T = tau + w: the in-drive window w (from delay + tau after the edge to delay after neutral)
// is the shortest whose design SE detects r_ref/kQ with power 1-beta at the decision level (half of the rate variance
// is left to the pre-drive slope). At least six in-drive samples (four-parameter consistency fit + 2 dof).
inline uint32_t ratePlanMs(const NoiseModel& m, float r_ref, float dead_s, float tau_s, uint32_t cap_ms, float* win_s) {
  (void)dead_s;   // the window starts and ends one identified delay after the command edges: T itself excludes it
  const float target = r_ref / ((m.tcrit + kStatZBeta) * kStatKq) / sqrtf(2.0f);
  const float wmin = 5.0f / fmaxf(m.hz, 1e-3f), wmax = (float)cap_ms * 0.001f - fmaxf(tau_s, 0);
  float w = wmin;
  if (!(target > 0) || !isfinite(target) || !(wmax > wmin)) w = wmax > wmin ? wmax : wmin;
  else if (rateDesignSe(m, tau_s, wmin) > target) {
    float lo = wmin, hi = wmax;
    if (rateDesignSe(m, tau_s, hi) > target) lo = hi;
    else for (int i = 0; i < 24 && hi - lo > 0.002f; ++i) { const float mid = 0.5f * (lo + hi); if (rateDesignSe(m, tau_s, mid) > target) lo = mid; else hi = mid; }
    w = lo < hi ? hi : lo;
  }
  if (win_s) *win_s = w;
  const float ms = 1000.0f * (fmaxf(tau_s, 0) + w);
  if (!(ms > 0) || !isfinite(ms) || ms > (float)cap_ms) return cap_ms;
  return (uint32_t)ceilf(ms);
}
// Upper-bound response (mm) of a rectangle at u for T seconds, from the measured rows of this direction at the
// smallest measured amplitude >= u (rate and jump upper confidence), else from the high-amplitude fit A_hi over T_hi
// (an upper bound for T >= T_hi when the jump is non-negative). The open goal stop still ends a drive at the target.
inline float rateUpperResponse(const RateDir& d, uint16_t u, float T, float tcrit, float a_hi, float t_hi) {
  int best = -1;
  for (int i = 0; i < d.n; ++i) if (d.amp[i].u >= u && (d.amp[i].cls == kRcMove || d.amp[i].cls == kRcStall) && (best < 0 || d.amp[i].u < d.amp[best].u)) best = i;
  if (best >= 0) {
    const RateAmp& a = d.amp[best];
    return fmaxf(0, a.j + tcrit * a.se_j) + fmaxf(0, a.r + tcrit * a.se_r) * T;
  }
  return (t_hi > 0 && a_hi > 0) ? a_hi * fmaxf(1.0f, T / t_hi) : INFINITY;
}

// Speed model per direction from the moving amplitudes: weighted least squares r = k (u - u0). Reported: the point
// estimates k, u0, the UPPER confidence bound k_up of the slope and the LOWER confidence bound u0_low of the intercept.
// (rateSynthesize uses the point slope for SIMC with the design gain never below k_up / GM_tight, and the start offset
// max(u0, u0_low) kept below the smallest moving amplitude.) A stalled amplitude is "not detectably moving", not "zero
// speed": it bounds u0 from below only through its measured rate, u0 >= u_s - (r_s + t se_s) / k_low.
// R22B: when the moving rates scatter about the line more than their own SEs allow (chi^2/dof > 1), se_k and se_u0 are
// scaled by sqrt(chi^2/dof) (Birge ratio; the Particle Data Group scale-factor practice) so the reported intervals
// carry the measured inconsistency instead of the rows' SEs alone.
// R22C model domain, decided BEFORE any candidate:
//   * steady speed: each moving row's in-drive curvature is individually insignificant, but a common sign across rows is a
//     systematic non-steady speed (deceleration/acceleration inside every drive); the pooled Stouffer z = sum(z_i)/sqrt(m)
//     of the moving rows is tested at the decision quantile (Stouffer et al. 1949; Whitlock 2005) -> kRfCurved;
//   * straight speed line: a chi-square lack of fit beyond its upper quantile at alpha means the moving rates contradict
//     r = k (u - u0), so the extrapolated intercept is not identified -> kRfMisfit (refused, not widened). Scatter that is
//     consistent with the line keeps the Birge scaling of R22B.
inline uint8_t rateDirModel(RateDir* d, float tcrit) {
  float sw = 0, su = 0, sr = 0, suu = 0, sur = 0; int n = 0; uint16_t umin = 0xFFFF;
  float zs = 0; int zn = 0;
  for (int i = 0; i < d->n; ++i) {
    const RateAmp& a = d->amp[i]; if (a.cls != kRcMove || !(a.se_r > 0)) continue;
    const float w = 1 / (a.se_r * a.se_r); sw += w; su += w * a.u; sr += w * a.r; suu += w * a.u * a.u; sur += w * a.u * a.r; ++n;
    if (a.u < umin) umin = a.u;
    if (isfinite(a.curv) && a.curv_se > 0 && isfinite(a.curv_se)) { zs += a.curv / a.curv_se; ++zn; }
  }
  d->cz = zn > 0 ? zs / sqrtf((float)zn) : 0; d->lof = 0; d->lofq = 0;
  if (zn >= 2 && fabsf(d->cz) > tcrit) return kRfCurved;
  if (n < 3) return kRfTooFew;   // R22C: a two-point line cannot be tested for lack of fit (not identifiable as a straight line)
  const float mu = su / sw, mr = sr / sw, Suu = suu - sw * mu * mu, Sur = sur - sw * mu * mr;
  if (!(Suu > 0)) return kRfTooFew;
  const float k = Sur / Suu;
  if (!(k > 0) || !isfinite(k)) return kRfSlope;
  // Residual consistency with the measured rate SEs (chi-square, n-2 dof). R22C: an inconsistent (curved) speed curve is
  // refused (kRfMisfit below); R22B used the steepest adjacent secant as the slope bound and kept the extrapolated intercept.
  float chi = 0;
  for (int i = 0; i < d->n; ++i) { const RateAmp& a = d->amp[i]; if (a.cls != kRcMove || !(a.se_r > 0)) continue; const float e = (a.r - mr - k * (a.u - mu)) / a.se_r; chi += e * e; }
  const float birge = n > 2 ? fmaxf(1.0f, sqrtf(chi / (float)(n - 2))) : 1.0f;
  const float se_k = sqrtf(1 / Suu) * birge;
  float k_up = k + tcrit * se_k;
  const float u0 = mu - mr / k;
  const float se_u0 = birge * sqrtf(1 / sw + (mu - u0) * (mu - u0) / Suu) / k;   // delta method on the intercept
  if (n > 2) { d->lof = chi / (float)(n - 2); d->lofq = chi2UpperOverDf(kStatZAlpha, (float)(n - 2)); }
  if (n > 2 && d->lof > d->lofq) { d->k = k; d->se_k = se_k; d->u0 = u0; d->se_u0 = se_u0; d->birge = birge; return kRfMisfit; }
  // R22B identification consistency: the line must agree with the measured bracket -- its intercept may not lie significantly
  // above the smallest moving amplitude, and no stalled amplitude may require an intercept significantly above it. An
  // inconsistent rate set is refused here, before any candidate. (An imprecise slope is not refused: the design gain is
  // never below k_up / GM_tight.)
  if (u0 - tcrit * se_u0 > (float)umin) { d->k = k; d->se_k = se_k; d->u0 = u0; d->se_u0 = se_u0; d->birge = birge; return kRfInconsistent; }
  float lo = u0 - tcrit * se_u0;
  const float k_low = k - tcrit * se_k;
  if (k_low > 0) for (int i = 0; i < d->n; ++i) {
    const RateAmp& a = d->amp[i]; if (a.cls != kRcStall) continue;
    const float b = (float)a.u - fmaxf(0, a.r + tcrit * a.se_r) / k_low;
    if (b > u0 + tcrit * se_u0) { d->k = k; d->se_k = se_k; d->u0 = u0; d->se_u0 = se_u0; d->birge = birge; return kRfInconsistent; }
    if (b > lo) lo = b;
  }
  if (!isfinite(lo)) lo = 0;
  if (lo > (float)umin - 1) lo = (float)umin - 1;
  if (lo < 0) lo = 0;
  d->k = k; d->se_k = se_k; d->k_up = k_up; d->u0 = u0; d->se_u0 = se_u0; d->u0_low = lo; d->birge = birge;
  return kRfOk;
}
inline uint8_t rateSynthesize(RateIdentDiag* id, float tcrit, float tau_s, float dead_s, uint16_t period_ms, uint16_t max_us, uint16_t min_us, SpeedConfig* out) {
  // SIMC uses the measured slope (point estimate): its own robustness margin covers estimation error, but the design gain
  // is never below k_up / GM_tight, so the loop stays stable for every slope inside the confidence interval. The start
  // offset is the measured dead-zone intercept, raised to its lower confidence bound if a stall contradicts it and kept
  // strictly below the smallest moving amplitude.
  SpeedConfig c; c.gain = 0; id->stage = kRfOk;
  for (int k = 0; k < 2; ++k) {
    RateDir& d = id->d[k];
    if (d.fail) { id->stage = d.fail; break; }
    const uint8_t st = rateDirModel(&d, tcrit);
    if (st) { d.fail = st; id->stage = st; break; }
    c.gain = fmaxf(c.gain, fmaxf(d.k, d.k_up / kSimcGmTight));
    float umin = 1e9f; for (int i = 0; i < d.n; ++i) if (d.amp[i].cls == kRcMove && d.amp[i].u < umin) umin = d.amp[i].u;
    float st0 = fmaxf(d.u0, d.u0_low); if (st0 > umin - 1) st0 = umin - 1; if (!(st0 >= 0)) st0 = 0;
    id->start[k] = st0;
  }
  if (!id->stage) {
    c.tau_s = tau_s; c.dead_s = dead_s;
    c.open_us = (uint16_t)floorf(id->start[0]); c.close_us = (uint16_t)floorf(id->start[1]);
    id->theta = dead_s + 0.0005f * (float)period_ms; id->tc = fmaxf(kSpdLambdaFloorS, fmaxf(tau_s, 3 * id->theta)); id->gain = c.gain;
    if (!synthesizeSpeedPid(c, period_ms) || c.open_us + min_us > max_us || c.close_us + min_us > max_us) id->stage = kRfRange;
  }
  if (out) *out = id->stage ? SpeedConfig() : c;
  return id->stage;
}

}  // namespace pc
