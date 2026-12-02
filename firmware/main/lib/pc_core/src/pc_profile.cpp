#include "pc_profile.h"
#include <math.h>
#include <string.h>
namespace pc {
static bool fin(float x) { return isfinite(x); }
static bool inr(float x, float a, float b) { return fin(x) && x >= a && x <= b; }
static float clamp(float x, float a, float b) { return fminf(b, fmaxf(a, x)); }
int knotCountForTravel(int deg) {
  return deg >= 360 && deg <= 690 && deg % 30 == 0 ? deg / 30 + 1 : 0;
}
int knotHour(int start, int dir, int i) {
  int v = (start - 1 + dir * i) % 12; return (v < 0 ? v + 12 : v) + 1;
}
bool validCurve(const ProgramData& p, float max) {
  if (p.count < 2 || p.count > kMaxKnots || !inr(max, 0, kPressureCeilMmH2O) ||
      !inr(p.meta.smooth_pct, 0, 100) || p.time[0] != 0 || p.time[p.count-1] != 1) return false;
  for (int i = 0; i < p.count; ++i) {
    if (!inr(p.time[i], 0, 1) || !inr(p.pressure[i], 0, max)) return false;
    // Very close binary32 positions are allowed. Preparation uses double
    // ratios and rejects a tangent not representable as finite binary32.
    if (i && p.time[i] <= p.time[i-1]) return false;
  }
  return true;
}
static double endpoint(double h0, double h1, double d0, double d1) {
  double d = ((2*h0+h1)*d0-h0*d1)/(h0+h1);
  if (d*d0 <= 0) return 0;
  if (d0*d1 <= 0 && fabs(d) > 3*fabs(d0)) return 3*d0;
  return d;
}
bool prepareProgram(const ProgramData& p, PreparedProgram& out) {
  if (!validCurve(p, kPressureCeilMmH2O)) return false;
  PreparedProgram q;
  q.count = p.count; q.blend = p.meta.smooth_pct / 100;
  double h[kMaxKnots], d[kMaxKnots];
  const int n = p.count;
  for (int i = 0; i < n; ++i) { q.time[i] = p.time[i]; q.pressure[i] = p.pressure[i]; }
  for (int i = 0; i < n-1; ++i) {
    h[i] = (double)p.time[i+1] - p.time[i];
    d[i] = ((double)p.pressure[i+1]-p.pressure[i])/h[i];
  }
  if (n == 2) q.tangent[0] = q.tangent[1] = (float)d[0];
  else {
    q.tangent[0] = (float)endpoint(h[0], h[1], d[0], d[1]);
    q.tangent[n-1] = (float)endpoint(h[n-2], h[n-3], d[n-2], d[n-3]);
    for (int i = 1; i < n-1; ++i) {
      const double w1 = 2*h[i]+h[i-1], w2 = h[i]+2*h[i-1];
      q.tangent[i] = d[i-1]*d[i] <= 0 ? 0 : (float)((w1+w2)/(w1/d[i-1]+w2/d[i]));
    }
  }
  for (int i = 0; i < n; ++i) if (!fin(q.tangent[i])) return false;
  out = q; return true;
}
float sampleProgram(const PreparedProgram& p, float f) {
  if (p.count < 2 || p.count > kMaxKnots) return 0;
  if (!fin(f) || f <= 0) return p.pressure[0];
  if (f >= 1) return p.pressure[p.count-1];
  int i = 0;
  while (i < p.count-2 && f > p.time[i+1]) ++i;
  if (f == p.time[i]) return p.pressure[i];
  if (f == p.time[i+1]) return p.pressure[i+1];
  const float h = p.time[i+1]-p.time[i], u = (f-p.time[i])/h;
  const float a = p.pressure[i], b = p.pressure[i+1], lin = a+(b-a)*u;
  const float u2 = u*u, u3 = u2*u;
  const float cubic = (2*u3-3*u2+1)*a+(u3-2*u2+u)*h*p.tangent[i]
                    +(-2*u3+3*u2)*b+(u3-u2)*h*p.tangent[i+1];
  return clamp(lin+p.blend*(clamp(cubic,fminf(a,b),fmaxf(a,b))-lin), fminf(a,b), fmaxf(a,b));
}
bool validName(const char* s) {
  if (!s) return false;
  int n = 0;
  for (; n <= kNameMax && s[n]; ++n) {
    char c = s[n];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
          (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
  }
  return n > 0 && n <= kNameMax;
}
bool validProgramContent(const ProgramData& p, float max, const char** reason) {
  const ProgramMeta& m = p.meta;
  const char* r = "";
  if (m.duration_ds < 1 || m.duration_ds > 6000 || m.delay_ds > 600) r = "시간 범위 오류";
  else if (!validCurve(p,max)) r = "제어점 개수/시간/압력/보간 범위 오류";
  else if (m.source > 2 || m.start_hour < 1 || m.start_hour > 12 || (m.dir != 1 && m.dir != -1) ||
           (m.wave_dir != 1 && m.wave_dir != -1) || !inr(m.wave_lo,0,kPressureCeilMmH2O) ||
           !inr(m.wave_hi,m.wave_lo,kPressureCeilMmH2O) || !inr(m.wave_start_clock,0,12) ||
           !inr(m.wave_end_clock,0,12) || !inr(m.wave_support,-0.5f,0.5f)) r = "편집 메타 범위 오류";
  else if (m.source == 1) {
    if (m.knot_count != p.count || knotCountForTravel(m.travel_deg) != p.count) r = "시계 편집 점 수 불일치";
    for (int i = 0; i < p.count && !*r; ++i)
      if (m.knots[i] != p.pressure[i] || p.time[i] != (float)i/(p.count-1)) r = "시계 편집 변경 후 재생성이 필요함";
  } else if (m.knot_count != 0 || m.smooth_pct != 0) r = "녹화/파형은 선형 제어점";
  if (reason) *reason = r;
  return !*r;
}
bool validateProgram(const ProgramData& p, float max, const char** reason) {
  if (!validName(p.meta.name)) {
    if (reason) *reason = "이름은 영문/숫자/-/_ 1~24자";
    return false;
  }
  return validProgramContent(p, max, reason);
}
bool buildKnotProfile(const ProgramMeta& m, ProgramData& out) {
  const int n = knotCountForTravel(m.travel_deg);
  if (n == 0 || m.knot_count != n || m.duration_ds < 1 || m.duration_ds > 6000 ||
      m.start_hour < 1 || m.start_hour > 12 || (m.dir != 1 && m.dir != -1)) return false;
  ProgramData q; q.meta = m; q.count = (uint8_t)n;
  for (int i = 0; i < n; ++i) { q.time[i] = (float)i/(n-1); q.pressure[i] = m.knots[i]; }
  PreparedProgram prepared;
  if (!prepareProgram(q,prepared)) return false;
  q.valid = true; out = q; return true;
}
static void insert(ProgramData& p, float t, float y) {
  int i = p.count-1;
  while (i > 0 && p.time[i] > t) { p.time[i+1] = p.time[i]; p.pressure[i+1] = p.pressure[i]; --i; }
  p.time[i+1] = t; p.pressure[i+1] = y; ++p.count;
}
static float linear(const ProgramData& p, float f) {
  int i = 0; while (i < p.count-2 && f > p.time[i+1]) ++i;
  return p.pressure[i]+(p.pressure[i+1]-p.pressure[i])*(f-p.time[i])/(p.time[i+1]-p.time[i]);
}
static float waveAt(const ProgramMeta& m, float a0, float total, float f) {
  const float x = a0+f*total;
  const float base = (cosf(x)+1)*0.5f*(m.wave_hi-m.wave_lo)+m.wave_lo;
  return base + (sinf(x)*m.wave_dir > 0 ? fminf(base-m.wave_lo,m.wave_hi-base)*m.wave_support : 0);
}
bool buildWave(const ProgramMeta& m, ProgramData& out) {
  if (m.duration_ds < 1 || m.duration_ds > 6000 || !inr(m.wave_lo,0,kPressureCeilMmH2O) ||
      !inr(m.wave_hi,m.wave_lo,kPressureCeilMmH2O) || !inr(m.wave_start_clock,0,12) ||
      !inr(m.wave_end_clock,0,12) || (m.wave_dir != 1 && m.wave_dir != -1) ||
      !inr(m.wave_support,-0.5f,0.5f)) return false;
  const float pi = 3.14159265358979323846f;
  const float start = fmodf(m.wave_start_clock,12)*pi/6;
  float extra = fmodf(m.wave_dir*(m.wave_end_clock-m.wave_start_clock),12);
  if (extra < 0) extra += 12;
  const float total = m.wave_dir*(12+extra)*pi/6;
  ProgramData q; q.meta = m; q.meta.knot_count = 0; q.meta.smooth_pct = 0;
  q.pressure[0] = waveAt(m,start,total,0); q.pressure[1] = waveAt(m,start,total,1);
  // Streaming certificate grid only at construction, never stored or played.
  const int grid = 16384;
  const float lipschitz = (m.wave_hi-m.wave_lo)*fabsf(total)*0.5f*(1+fabsf(m.wave_support));
  for (;;) {
    float worst = -1, at = 0, slope = 0;
    for (int i = 0; i < q.count-1; ++i)
      slope = fmaxf(slope,fabsf((q.pressure[i+1]-q.pressure[i])/(q.time[i+1]-q.time[i])));
    for (int j = 1; j < grid; ++j) {
      const float f = (float)j/grid;
      const float e = fabsf(waveAt(m,start,total,f)-linear(q,f));
      if (e > worst) { worst = e; at = f; }
    }
    if (worst+(lipschitz+slope)/(2*grid)+0.002f <= kReductionErrorMm) {
      q.valid = true; out = q; return true;
    }
    if (q.count == kMaxKnots) return false;
    insert(q,at,waveAt(m,start,total,at));
  }
}
namespace {
struct RecordingBlocks {
  float* first; float* second; int split;
  float& operator[](int i) const { return i < split ? first[i] : second[i-split]; }
};
bool reduceRecordingBlocks(RecordingBlocks y, int n, ProgramData& out, float* max_error) {
  if (!y.first || n < 2 || n > 6000 || y.split < 1 ||
      (n > y.split && !y.second)) return false;
  int first = -1, last = -1;
  for (int i = 0; i < n; ++i) if (fin(y[i])) { if (first < 0) first = i; last = i; }
  if (first < 0 || first == last) return false;
  for (int i = 0; i < first; ++i) y[i] = y[first];
  for (int i = last+1; i < n; ++i) y[i] = y[last];
  int a = first;
  while (a < last) {
    int b = a+1; while (b < last && !fin(y[b])) ++b;
    for (int i = a+1; i < b; ++i) y[i] = y[a]+(y[b]-y[a])*(float)(i-a)/(b-a);
    a = b;
  }
  ProgramData q; q.meta.source = 0; q.meta.duration_ds = (uint32_t)n-1;
  q.pressure[0] = y[0]; q.pressure[1] = y[n-1];
  for (;;) {
    float worst = 0; int at = 0;
    for (int i = 1; i < n-1; ++i) {
      const float e = fabsf(y[i]-linear(q,(float)i/(n-1)));
      if (e > worst) { worst = e; at = i; }
    }
    // Both curves linear between the union of retained/raw times. Those
    // retained times are raw knots, so raw-knot maxima certify all times.
    if (max_error) *max_error = worst;
    if (worst <= kReductionErrorMm) { q.valid = true; out = q; return true; }
    if (q.count == kMaxKnots) return false;
    insert(q,(float)at/(n-1),y[at]);
  }
}
} // namespace
bool reduceRecording(float* samples, int n, ProgramData& out, float* max_error) {
  return reduceRecordingBlocks({samples,nullptr,n},n,out,max_error);
}
bool reduceRecording(float* first, float* second, int split, int n,
                     ProgramData& out, float* max_error) {
  return reduceRecordingBlocks({first,second,split},n,out,max_error);
}
} // namespace pc
