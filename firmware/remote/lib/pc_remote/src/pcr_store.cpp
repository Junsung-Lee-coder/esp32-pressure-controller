#include "pcr_store.h"

#include <string.h>

#include "pcr_crypto.h"

namespace pcr {

SlotRecord::SlotRecord(Storage& st, const char* base_key) : st_(st), active_(-1), gen_(0), loaded_(false) {
  size_t n = strlen(base_key);
  if (n > 13) n = 13;
  for (int s = 0; s < 2; s++) {
    memcpy(key_[s], base_key, n);
    key_[s][n] = (char)('a' + s);
    key_[s][n + 1] = 0;
  }
}

bool SlotRecord::readSlot(int slot, uint8_t* payload, size_t cap, size_t* len, uint32_t* gen) {
  uint8_t raw[8 + MAX_PAYLOAD + 4];
  size_t n = 0;
  if (!st_.read(key_[slot], raw, sizeof raw, &n)) return false;
  if (n < 12 || n > sizeof raw) return false;
  if (raw[0] != 'P' || raw[1] != 'R' || raw[2] != 1) return false;
  size_t pl = raw[3];
  if (pl > MAX_PAYLOAD || n != 8 + pl + 4) return false;
  uint32_t crc = (uint32_t)raw[8 + pl] | ((uint32_t)raw[9 + pl] << 8) |
                 ((uint32_t)raw[10 + pl] << 16) | ((uint32_t)raw[11 + pl] << 24);
  if (crc != crc32(raw, 8 + pl)) return false;
  if (pl > cap) return false;
  memcpy(payload, raw + 8, pl);
  *len = pl;
  *gen = (uint32_t)raw[4] | ((uint32_t)raw[5] << 8) | ((uint32_t)raw[6] << 16) | ((uint32_t)raw[7] << 24);
  return true;
}

bool SlotRecord::load(uint8_t* payload, size_t cap, size_t* len) {
  uint8_t p[2][MAX_PAYLOAD];
  size_t l[2] = {0, 0};
  uint32_t g[2] = {0, 0};
  bool ok[2];
  for (int s = 0; s < 2; s++) ok[s] = readSlot(s, p[s], sizeof p[s], &l[s], &g[s]);
  loaded_ = true;
  int win = -1;
  if (ok[0] && ok[1]) win = ((int32_t)(g[0] - g[1]) >= 0) ? 0 : 1;
  else if (ok[0]) win = 0;
  else if (ok[1]) win = 1;
  if (win < 0) {
    active_ = -1;
    gen_ = 0;
    return false;
  }
  if (l[win] > cap) return false;
  memcpy(payload, p[win], l[win]);
  *len = l[win];
  active_ = win;
  gen_ = g[win];
  return true;
}

bool SlotRecord::store(const uint8_t* payload, size_t len) {
  if (len > MAX_PAYLOAD) return false;
  if (!loaded_) {
    uint8_t tmp[MAX_PAYLOAD];
    size_t tl;
    load(tmp, sizeof tmp, &tl);
  }
  int target = (active_ == 0) ? 1 : 0;
  uint32_t ng = gen_ + 1;
  uint8_t raw[8 + MAX_PAYLOAD + 4];
  raw[0] = 'P';
  raw[1] = 'R';
  raw[2] = 1;
  raw[3] = (uint8_t)len;
  raw[4] = (uint8_t)ng;
  raw[5] = (uint8_t)(ng >> 8);
  raw[6] = (uint8_t)(ng >> 16);
  raw[7] = (uint8_t)(ng >> 24);
  if (len) memcpy(raw + 8, payload, len);
  uint32_t crc = crc32(raw, 8 + len);
  raw[8 + len] = (uint8_t)crc;
  raw[9 + len] = (uint8_t)(crc >> 8);
  raw[10 + len] = (uint8_t)(crc >> 16);
  raw[11 + len] = (uint8_t)(crc >> 24);
  size_t total = 8 + len + 4;
  if (!st_.write(key_[target], raw, total)) return false;
  // read-back verify (detects a write that was acknowledged but not committed intact)
  uint8_t back[8 + MAX_PAYLOAD + 4];
  size_t bn = 0;
  if (!st_.read(key_[target], back, sizeof back, &bn)) return false;
  if (bn != total || memcmp(back, raw, total) != 0) return false;
  active_ = target;
  gen_ = ng;
  return true;
}

}  // namespace pcr
