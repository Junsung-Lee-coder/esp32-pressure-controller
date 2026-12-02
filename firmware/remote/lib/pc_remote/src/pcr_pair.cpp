#include "pcr_pair.h"

#include <string.h>

#include "pcr_crypto.h"

namespace pcr {

static void label(Sha256& s, const char* l) { s.update((const uint8_t*)l, strlen(l)); }

void pair_commit(const uint8_t pkr[32], const uint8_t nr[16], uint8_t out[16]) {
  Sha256 s;
  label(s, "PCR1-COMMIT");
  s.update(pkr, 32);
  s.update(nr, 16);
  uint8_t h[32];
  s.final(h);
  memcpy(out, h, 16);
}

void pair_transcript_hash(const Transcript& t, uint8_t th[32]) {
  Sha256 s;
  label(s, "PCR1-TH");
  s.update(t.sid, 2);
  s.update(t.pkr, 32);
  s.update(t.pkm, 32);
  s.update(t.nr, 16);
  s.update(t.nm, 16);
  s.final(th);
}

void pair_sas(const uint8_t th[32], char out[8]) {
  Sha256 s;
  label(s, "PCR1-SAS");
  s.update(th, 32);
  uint8_t h[32];
  s.final(h);
  uint32_t v = ((uint32_t)h[0] << 24) | ((uint32_t)h[1] << 16) | ((uint32_t)h[2] << 8) | h[3];
  v %= 1000000u;
  for (int i = 5; i >= 0; i--) {
    out[i] = (char)('0' + (v % 10));
    v /= 10;
  }
  out[6] = 0;
  out[7] = 0;
}

static void expand_label(const uint8_t prk[32], const char* l, uint8_t* out, size_t n) {
  hkdf_expand(prk, (const uint8_t*)l, strlen(l), out, n);
}

bool pair_derive(const uint8_t shared[32], const uint8_t th[32], SessionKeys* k) {
  if (is_all_zero(shared, 32)) return false;
  uint8_t prk[32];
  hkdf_extract(th, 32, shared, 32, prk);
  expand_label(prk, "PCR1-KAUTH", k->k_auth, 32);
  expand_label(prk, "PCR1-KCONF", k->k_conf, 32);
  expand_label(prk, "PCR1-RID", k->rid, 4);
  secure_zero(prk, sizeof prk);
  return true;
}

void pair_confirm_tag(const uint8_t k_conf[32], bool from_main, const uint8_t th[32],
                      uint8_t out[16]) {
  HmacSha256 h;
  h.init(k_conf, 32);
  const char* l = from_main ? "PCR1-CONFIRM-M" : "PCR1-CONFIRM-R";
  h.update((const uint8_t*)l, strlen(l));
  h.update(th, 32);
  uint8_t t[32];
  h.final(t);
  memcpy(out, t, 16);
}

void press_mac(const uint8_t k_auth[32], const uint8_t rid[4], uint32_t counter,
               uint8_t out[wire::MAC_LEN]) {
  HmacSha256 h;
  h.init(k_auth, 32);
  h.update((const uint8_t*)"PCR1-PRESS", 10);
  uint8_t m[9];
  m[0] = wire::tag_byte(wire::F_PRESS);
  memcpy(m + 1, rid, 4);
  m[5] = (uint8_t)counter;
  m[6] = (uint8_t)(counter >> 8);
  m[7] = (uint8_t)(counter >> 16);
  m[8] = (uint8_t)(counter >> 24);
  h.update(m, 9);
  uint8_t t[32];
  h.final(t);
  memcpy(out, t, wire::MAC_LEN);
}

}  // namespace pcr
