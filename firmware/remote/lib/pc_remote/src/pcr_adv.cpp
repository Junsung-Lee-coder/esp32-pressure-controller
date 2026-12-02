#include <string.h>

#include "pc_remote.h"

namespace pcr {

void AdvSchedule::set(const uint8_t frames[][31], const uint8_t* lens, uint8_t n, uint8_t kind,
                      uint32_t slot_ms, uint32_t total_ms, uint16_t interval_ms, uint32_t now_ms) {
  if (n > 3) n = 3;
  n_ = n;
  for (uint8_t i = 0; i < n; i++) {
    memcpy(f_[i], frames[i], 31);
    l_[i] = lens[i];
  }
  kind_ = kind;
  slot_ms_ = slot_ms ? slot_ms : 1;
  total_ms_ = total_ms;
  interval_ = interval_ms;
  start_ = now_ms;
  next_idx_ = 0;
  slot_live_ = false;
  slot_start_ = now_ms;
  slot_len_ = 0;
  active_ = (n > 0 && total_ms > 0);
}

bool AdvSchedule::active(uint32_t now_ms) const {
  return active_ && (uint32_t)(now_ms - start_) < total_ms_;
}

bool AdvSchedule::next(AdvOut* out, uint32_t now_ms) {
  if (!active_) return false;
  uint32_t el = now_ms - start_;
  if (el >= total_ms_) {
    active_ = false;
    return false;
  }
  if (slot_live_ && (uint32_t)(now_ms - slot_start_) < slot_len_) return false;
  uint32_t rem = total_ms_ - el;
  uint32_t d = slot_ms_ < rem ? slot_ms_ : rem;
  uint8_t idx = (uint8_t)(next_idx_ % n_);
  memset(out, 0, sizeof *out);
  memcpy(out->data, f_[idx], l_[idx]);
  out->len = l_[idx];
  out->scanrsp_len = 0;
  out->interval_ms = interval_;
  out->duration_ms = d;
  out->kind = kind_;
  slot_live_ = true;
  slot_start_ = now_ms;
  slot_len_ = d;
  next_idx_++;
  return true;
}

}  // namespace pcr
