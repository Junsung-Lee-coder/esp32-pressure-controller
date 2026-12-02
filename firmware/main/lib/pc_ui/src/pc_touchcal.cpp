// pc_touchcal.cpp
#include "pc_touchcal.h"
#include <math.h>

namespace pc {

bool fitAffine(const float* rx, const float* ry, const float* sx, const float* sy, int n, float m[6], float* rms) {
  if (n < 3 || !rx || !ry || !sx || !sy || !m) return false;
  double mx = 0, my = 0, msx = 0, msy = 0;
  for (int i = 0; i < n; i++) {
    if (!(isfinite(rx[i]) && isfinite(ry[i]) && isfinite(sx[i]) && isfinite(sy[i]))) return false;
    mx += rx[i]; my += ry[i]; msx += sx[i]; msy += sy[i];
  }
  mx /= n; my /= n; msx /= n; msy /= n;
  double suu = 0, suv = 0, svv = 0, pux = 0, pvx = 0, puy = 0, pvy = 0;
  for (int i = 0; i < n; i++) {
    const double u = rx[i] - mx, v = ry[i] - my, dx = sx[i] - msx, dy = sy[i] - msy;
    suu += u * u; suv += u * v; svv += v * v;
    pux += u * dx; pvx += v * dx; puy += u * dy; pvy += v * dy;
  }
  const double det = suu * svv - suv * suv;
  if (!(det > 1e-9 * (suu * svv) + 1e-12) || !(suu > 0) || !(svv > 0)) return false;
  const double a = (pux * svv - pvx * suv) / det, b = (pvx * suu - pux * suv) / det;
  const double d = (puy * svv - pvy * suv) / det, e = (pvy * suu - puy * suv) / det;
  const double c = msx - a * mx - b * my, f = msy - d * mx - e * my;
  double ss = 0;
  for (int i = 0; i < n; i++) {
    const double ex = a * rx[i] + b * ry[i] + c - sx[i], ey = d * rx[i] + e * ry[i] + f - sy[i];
    ss += ex * ex + ey * ey;
  }
  m[0] = (float)a; m[1] = (float)b; m[2] = (float)c; m[3] = (float)d; m[4] = (float)e; m[5] = (float)f;
  if (rms) *rms = (float)sqrt(ss / n);
  return true;
}

}  // namespace pc
