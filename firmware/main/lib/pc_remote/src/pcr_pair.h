// pc_remote: key agreement helpers shared by MainLink and RemoteLink (and mirrored in
// remote/linux/pcr_proto.py; cross-checked by remote/tests/vectors.json).
#ifndef PCR_PAIR_H
#define PCR_PAIR_H

#include <stddef.h>
#include <stdint.h>

#include "pcr_wire.h"

namespace pcr {

struct Transcript {
  uint8_t sid[2];
  uint8_t pkr[32];
  uint8_t pkm[32];
  uint8_t nr[16];
  uint8_t nm[16];
};

struct SessionKeys {
  uint8_t k_auth[32];
  uint8_t k_conf[32];
  uint8_t rid[4];
};

// commit = SHA256("PCR1-COMMIT" || pkr || nr)[0:16]
void pair_commit(const uint8_t pkr[32], const uint8_t nr[16], uint8_t out[16]);
// th = SHA256("PCR1-TH" || sid || pkr || pkm || nr || nm)
void pair_transcript_hash(const Transcript& t, uint8_t th[32]);
// SAS = BE32(SHA256("PCR1-SAS" || th)[0:4]) mod 1e6 as 6 ASCII digits + NUL
void pair_sas(const uint8_t th[32], char out[8]);
// prk = HKDF-Extract(salt=th, ikm=shared); k_auth/k_conf/rid = Expand(prk, label, n). false if the
// shared secret is all zero (low-order peer key).
bool pair_derive(const uint8_t shared[32], const uint8_t th[32], SessionKeys* keys);
// tag16 = HMAC(k_conf, "PCR1-CONFIRM-M"|"PCR1-CONFIRM-R" || th)[0:16]
void pair_confirm_tag(const uint8_t k_conf[32], bool from_main, const uint8_t th[32],
                      uint8_t out[16]);
// mac12 = HMAC(k_auth, "PCR1-PRESS" || 0x11 || rid || counter_le)[0:12]
void press_mac(const uint8_t k_auth[32], const uint8_t rid[4], uint32_t counter,
               uint8_t out[wire::MAC_LEN]);

}  // namespace pcr

#endif
