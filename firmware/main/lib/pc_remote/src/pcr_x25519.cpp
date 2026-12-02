#include "pcr_x25519.h"

#include <string.h>

#include "pcr_crypto.h"

namespace pcr {

namespace {

typedef int64_t i64;

const gf25519 k121665 = {0xDB41, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

void car25519(gf25519 o) {
  for (int i = 0; i < 16; i++) {
    o[i] += (i64)65536;
    i64 c = o[i] >> 16;  // arithmetic shift (gcc/clang), value is non-negative here
    o[(i + 1) * (i < 15)] += c - 1 + 37 * (c - 1) * (i == 15);
    o[i] -= c * 65536;
  }
}

void sel25519(gf25519 p, gf25519 q, int b) {
  i64 c = ~((i64)b - 1);
  for (int i = 0; i < 16; i++) {
    i64 t = c & (p[i] ^ q[i]);
    p[i] ^= t;
    q[i] ^= t;
  }
}

void pack25519(uint8_t* o, const gf25519 n) {
  gf25519 m, t;
  for (int i = 0; i < 16; i++) t[i] = n[i];
  car25519(t);
  car25519(t);
  car25519(t);
  for (int j = 0; j < 2; j++) {
    m[0] = t[0] - 0xffed;
    for (int i = 1; i < 15; i++) {
      m[i] = t[i] - 0xffff - ((m[i - 1] >> 16) & 1);
      m[i - 1] &= 0xffff;
    }
    m[15] = t[15] - 0x7fff - ((m[14] >> 16) & 1);
    int b = (int)((m[15] >> 16) & 1);
    m[14] &= 0xffff;
    sel25519(t, m, 1 - b);
  }
  for (int i = 0; i < 16; i++) {
    o[2 * i] = (uint8_t)(t[i] & 0xff);
    o[2 * i + 1] = (uint8_t)(t[i] >> 8);
  }
}

void unpack25519(gf25519 o, const uint8_t* n) {
  for (int i = 0; i < 16; i++) o[i] = (i64)n[2 * i] + ((i64)n[2 * i + 1] * 256);
  o[15] &= 0x7fff;
}

void fadd(gf25519 o, const gf25519 a, const gf25519 b) {
  for (int i = 0; i < 16; i++) o[i] = a[i] + b[i];
}
void fsub(gf25519 o, const gf25519 a, const gf25519 b) {
  for (int i = 0; i < 16; i++) o[i] = a[i] - b[i];
}
void fmul(gf25519 o, const gf25519 a, const gf25519 b) {
  i64 t[31];
  for (int i = 0; i < 31; i++) t[i] = 0;
  for (int i = 0; i < 16; i++)
    for (int j = 0; j < 16; j++) t[i + j] += a[i] * b[j];
  for (int i = 0; i < 15; i++) t[i] += 38 * t[i + 16];
  for (int i = 0; i < 16; i++) o[i] = t[i];
  car25519(o);
  car25519(o);
}
void fsqr(gf25519 o, const gf25519 a) { fmul(o, a, a); }

void ladder_step(X25519Job& j) {
  gf25519 e, f;
  i64 r = (j.z[j.i >> 3] >> (j.i & 7)) & 1;
  sel25519(j.a, j.b, (int)r);
  sel25519(j.c, j.d, (int)r);
  fadd(e, j.a, j.c);
  fsub(j.a, j.a, j.c);
  fadd(j.c, j.b, j.d);
  fsub(j.b, j.b, j.d);
  fsqr(j.d, e);
  fsqr(f, j.a);
  fmul(j.a, j.c, j.a);
  fmul(j.c, j.b, e);
  fadd(e, j.a, j.c);
  fsub(j.a, j.a, j.c);
  fsqr(j.b, j.a);
  fsub(j.c, j.d, f);
  fmul(j.a, j.c, k121665);
  fadd(j.a, j.a, j.d);
  fmul(j.c, j.c, j.a);
  fmul(j.a, j.d, f);
  fmul(j.d, j.b, j.x);
  fsqr(j.b, e);
  sel25519(j.a, j.b, (int)r);
  sel25519(j.c, j.d, (int)r);
}

}  // namespace

void x25519_job_init(X25519Job& j, const uint8_t scalar[32], const uint8_t point[32]) {
  memset(&j, 0, sizeof j);
  memcpy(j.z, scalar, 32);
  j.z[31] = (uint8_t)((j.z[31] & 127) | 64);
  j.z[0] &= 248;
  unpack25519(j.x, point);
  for (int k = 0; k < 16; k++) {
    j.b[k] = j.x[k];
    j.a[k] = 0;
    j.c[k] = 0;
    j.d[k] = 0;
  }
  j.a[0] = 1;
  j.d[0] = 1;
  j.i = 254;
  j.phase = 1;
}

bool x25519_job_step(X25519Job& j, uint32_t budget) {
  if (budget == 0) budget = 1;
  while (j.phase != 3 && budget > 0) {
    if (j.phase == 1) {
      ladder_step(j);
      j.i--;
      budget = budget > 5 ? budget - 5 : 0;
      if (j.i < 0) {
        // x = a * inverse(c); x keeps the 'x' coordinate slot reused as the inversion accumulator
        // inversion: acc = c, base = c
        for (int k = 0; k < 16; k++) j.d[k] = j.c[k];  // base value for multiplications
        for (int k = 0; k < 16; k++) j.b[k] = j.c[k];  // accumulator
        j.i = 253;
        j.phase = 2;
      }
    } else {  // phase 2: inversion by square-and-multiply with public exponent p-2
      fsqr(j.b, j.b);
      if (j.i != 2 && j.i != 4) fmul(j.b, j.b, j.d);
      j.i--;
      budget--;
      if (j.i < 0) {
        fmul(j.a, j.a, j.b);
        pack25519(j.result, j.a);
        j.phase = 3;
      }
    }
  }
  return j.phase == 3;
}

void x25519_job_wipe(X25519Job& j) { secure_zero(&j, sizeof j); }

void x25519(uint8_t out[32], const uint8_t scalar[32], const uint8_t point[32]) {
  X25519Job j;
  x25519_job_init(j, scalar, point);
  while (!x25519_job_step(j, 1000000)) {
  }
  memcpy(out, j.result, 32);
  x25519_job_wipe(j);
}

void x25519_base(uint8_t out[32], const uint8_t scalar[32]) {
  uint8_t base[32];
  memset(base, 0, 32);
  base[0] = 9;
  x25519(out, scalar, base);
}

}  // namespace pcr
