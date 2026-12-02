// pc_touchcal.h -- affine touch calibration fit (raw controller coords -> screen pixels).
#pragma once
namespace pc {

// Least-squares fit of  sx = m[0]*rx + m[1]*ry + m[2],  sy = m[3]*rx + m[4]*ry + m[5]  from n >= 3 points.
// Returns false for fewer than 3 points, collinear/degenerate input or non-finite values.
// rms (optional): root-mean-square residual distance in screen pixels.
bool fitAffine(const float* rx, const float* ry, const float* sx, const float* sy, int n, float m[6], float* rms);

// Apply the map (convenience for firmware and tests).
inline void applyAffine(const float m[6], float rx, float ry, float* x, float* y) {
  *x = m[0] * rx + m[1] * ry + m[2];
  *y = m[3] * rx + m[4] * ry + m[5];
}

}  // namespace pc
