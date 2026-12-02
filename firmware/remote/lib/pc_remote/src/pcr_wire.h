// pc_remote: byte-exact wire format (see docs/PROTOCOL.md). All frames travel in ONE BLE
// "Manufacturer Specific Data" AD structure of a legacy advertisement:
//   [len][0xFF][CID lo][CID hi][ body ... ]      (len = 3 + body length)
// The largest AD structure is 25 bytes, leaving 6 spare bytes of the 31-byte legacy payload
// (room for a host stack that prepends Flags(3) + TX-power(3)).
#ifndef PCR_WIRE_H
#define PCR_WIRE_H

#include <stddef.h>
#include <stdint.h>

namespace pcr {
namespace wire {

const uint16_t CID = 0xFFFF;  // Bluetooth SIG "reserved for testing" company identifier
const uint8_t VER = 1;
const size_t MAX_ADV = 31;
const size_t MAC_LEN = 12;  // truncated HMAC-SHA256 tag on PRESS frames
const size_t BLOB_LEN = 16;
const size_t FRAGS = 3;  // 3 x 16 bytes = 48 bytes (public key 32 + commit/nonce 16)

enum FrameType : uint8_t {
  F_PRESS = 1,    // remote -> main
  F_HELLO = 2,    // remote -> main   fragment idx 0..2: pkr[0:16], pkr[16:32], commit
  F_ACCEPT = 3,   // main   -> remote fragment idx 0..2: pkm[0:16], pkm[16:32], nm
  F_REVEAL = 4,   // remote -> main   nr
  F_CONFIRM = 5,  // main   -> remote tag16
  F_FINISH = 6,   // remote -> main   tag16
  F_ABORT = 7     // either (unauthenticated hint)  reason byte
};

// body lengths
const size_t LEN_PRESS = 1 + 4 + 4 + MAC_LEN;   // 21
const size_t LEN_FRAG = 1 + 2 + 1 + BLOB_LEN;   // 20
const size_t LEN_BLOB = 1 + 2 + BLOB_LEN;       // 19
const size_t LEN_ABORT = 1 + 2 + 1;             // 4

struct Frame {
  uint8_t type;
  uint8_t idx;
  uint8_t reason;
  uint8_t sid[2];
  uint8_t rid[4];
  uint32_t counter;
  uint8_t data[BLOB_LEN];
  uint8_t mac[MAC_LEN];
};

inline uint8_t tag_byte(uint8_t type) { return (uint8_t)((VER << 4) | (type & 0x0F)); }

// Body encoders. `out` must hold >= 21 bytes. Return body length.
size_t enc_press(uint8_t* out, const uint8_t rid[4], uint32_t counter, const uint8_t mac[MAC_LEN]);
size_t enc_frag(uint8_t* out, uint8_t type, const uint8_t sid[2], uint8_t idx,
                const uint8_t data[BLOB_LEN]);
size_t enc_blob(uint8_t* out, uint8_t type, const uint8_t sid[2], const uint8_t data[BLOB_LEN]);
size_t enc_abort(uint8_t* out, const uint8_t sid[2], uint8_t reason);

// Wrap body into a manufacturer-data AD. out must hold 31 bytes. Returns total length or 0.
size_t ad_wrap(uint8_t* out, const uint8_t* body, size_t body_len);

// Find our manufacturer-data AD in an arbitrary advertisement payload (adv data, optionally
// followed by scan-response bytes). Bounds-checked; tolerant of other AD structures.
bool ad_find(const uint8_t* payload, size_t len, const uint8_t** body, size_t* body_len);

// Strict parser: exact length per type, version nibble must be 1, idx < 3. false on anything else.
bool frame_parse(const uint8_t* body, size_t body_len, Frame* out);

}  // namespace wire
}  // namespace pcr

#endif
