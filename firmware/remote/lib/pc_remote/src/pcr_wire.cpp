#include "pcr_wire.h"

#include <string.h>

namespace pcr {
namespace wire {

static void put32le(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}
static uint32_t get32le(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

size_t enc_press(uint8_t* out, const uint8_t rid[4], uint32_t counter, const uint8_t mac[MAC_LEN]) {
  out[0] = tag_byte(F_PRESS);
  memcpy(out + 1, rid, 4);
  put32le(out + 5, counter);
  memcpy(out + 9, mac, MAC_LEN);
  return LEN_PRESS;
}

size_t enc_frag(uint8_t* out, uint8_t type, const uint8_t sid[2], uint8_t idx,
                const uint8_t data[BLOB_LEN]) {
  out[0] = tag_byte(type);
  out[1] = sid[0];
  out[2] = sid[1];
  out[3] = idx;
  memcpy(out + 4, data, BLOB_LEN);
  return LEN_FRAG;
}

size_t enc_blob(uint8_t* out, uint8_t type, const uint8_t sid[2], const uint8_t data[BLOB_LEN]) {
  out[0] = tag_byte(type);
  out[1] = sid[0];
  out[2] = sid[1];
  memcpy(out + 3, data, BLOB_LEN);
  return LEN_BLOB;
}

size_t enc_abort(uint8_t* out, const uint8_t sid[2], uint8_t reason) {
  out[0] = tag_byte(F_ABORT);
  out[1] = sid[0];
  out[2] = sid[1];
  out[3] = reason;
  return LEN_ABORT;
}

size_t ad_wrap(uint8_t* out, const uint8_t* body, size_t body_len) {
  if (body_len + 4 > MAX_ADV) return 0;
  out[0] = (uint8_t)(3 + body_len);
  out[1] = 0xFF;
  out[2] = (uint8_t)(CID & 0xFF);
  out[3] = (uint8_t)(CID >> 8);
  memcpy(out + 4, body, body_len);
  return body_len + 4;
}

bool ad_find(const uint8_t* payload, size_t len, const uint8_t** body, size_t* body_len) {
  size_t pos = 0;
  while (pos < len) {
    size_t l = payload[pos];
    if (l == 0) break;                 // padding / end
    if (pos + 1 + l > len) break;      // truncated structure
    if (l >= 3 && payload[pos + 1] == 0xFF && payload[pos + 2] == (uint8_t)(CID & 0xFF) &&
        payload[pos + 3] == (uint8_t)(CID >> 8)) {
      *body = payload + pos + 4;
      *body_len = l - 3;
      return true;
    }
    pos += 1 + l;
  }
  return false;
}

bool frame_parse(const uint8_t* b, size_t n, Frame* f) {
  if (n < 1) return false;
  if ((b[0] >> 4) != VER) return false;
  memset(f, 0, sizeof *f);
  f->type = (uint8_t)(b[0] & 0x0F);
  switch (f->type) {
    case F_PRESS:
      if (n != LEN_PRESS) return false;
      memcpy(f->rid, b + 1, 4);
      f->counter = get32le(b + 5);
      memcpy(f->mac, b + 9, MAC_LEN);
      return true;
    case F_HELLO:
    case F_ACCEPT:
      if (n != LEN_FRAG) return false;
      memcpy(f->sid, b + 1, 2);
      f->idx = b[3];
      if (f->idx >= FRAGS) return false;
      memcpy(f->data, b + 4, BLOB_LEN);
      return true;
    case F_REVEAL:
    case F_CONFIRM:
    case F_FINISH:
      if (n != LEN_BLOB) return false;
      memcpy(f->sid, b + 1, 2);
      memcpy(f->data, b + 3, BLOB_LEN);
      return true;
    case F_ABORT:
      if (n != LEN_ABORT) return false;
      memcpy(f->sid, b + 1, 2);
      f->reason = b[3];
      return true;
    default:
      return false;
  }
}

}  // namespace wire
}  // namespace pcr
