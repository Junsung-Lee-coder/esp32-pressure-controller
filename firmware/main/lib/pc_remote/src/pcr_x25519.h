// pc_remote: X25519 (RFC 7748), TweetNaCl-style 16x16-bit limb arithmetic, written from the
// public-domain algorithm description. Provides a one-shot call and a resumable "job" so the main
// unit can spread one scalar multiplication over many tick() calls (never block the control loop).
//
// NOT hardened against power/EM side channels; timing is key-independent in the ladder
// (conditional swaps are masks), the inversion exponent is the public constant p-2.
#ifndef PCR_X25519_H
#define PCR_X25519_H

#include <stddef.h>
#include <stdint.h>

namespace pcr {

// out = X25519(scalar, point). Always succeeds. Caller checks for all-zero output (low order).
void x25519(uint8_t out[32], const uint8_t scalar[32], const uint8_t point[32]);
void x25519_base(uint8_t out[32], const uint8_t scalar[32]);  // point = 9

typedef int64_t gf25519[16];

struct X25519Job {
  uint8_t z[32];       // clamped scalar
  gf25519 x, a, b, c, d;
  int32_t i;           // ladder bit index (254..0), then inversion index (253..0)
  uint8_t phase;       // 0 idle, 1 ladder, 2 inversion, 3 done
  uint8_t result[32];
};

// Cost units: one ladder iteration = 5 units, one inversion iteration = 1 unit.
// Full multiplication = 255*5 + 254 + 1 ~= 1530 units.
void x25519_job_init(X25519Job& j, const uint8_t scalar[32], const uint8_t point[32]);
bool x25519_job_step(X25519Job& j, uint32_t budget_units);  // true when finished
inline bool x25519_job_done(const X25519Job& j) { return j.phase == 3; }
void x25519_job_wipe(X25519Job& j);

}  // namespace pcr

#endif
