#include "pcr_button.h"

namespace pcr {

const char* pin_name(PinId p) { return p == PinId::D3 ? "D3" : "D10"; }

Button::Button(const ButtonConfig& cfg)
    : cfg_(cfg), deb_(false), cand_active_(false), cand_level_(false), cand_since_(0), press_start_(0),
      long_fired_(false), ignore_until_release_(false), pending_tap_(false), stuck_(false), hold_start_(0) {}

void Button::begin(bool pressed_raw, uint32_t now_ms, WakeCause cause) {
  deb_ = false;
  cand_active_ = false;
  long_fired_ = false;
  ignore_until_release_ = false;
  pending_tap_ = false;
  stuck_ = false;
  hold_start_ = now_ms;
  if (pressed_raw) {
    deb_ = true;
    press_start_ = now_ms;
    hold_start_ = now_ms;
    if (cause == WakeCause::ColdBoot) {
      ignore_until_release_ = true;  // stuck / held-at-boot: never a gesture
    }
  } else if (cause == WakeCause::ButtonWake && cfg_.tap_on_released_wake) {
    pending_tap_ = true;
  }
}

Gesture Button::update(bool raw, uint32_t now) {
  if (pending_tap_) {
    pending_tap_ = false;
    return Gesture::Short;
  }
  // debounce state machine
  if (raw != deb_) {
    if (!cand_active_ || cand_level_ != raw) {
      cand_active_ = true;
      cand_level_ = raw;
      cand_since_ = now;
    } else if ((uint32_t)(now - cand_since_) >= cfg_.debounce_ms) {
      // accepted edge
      cand_active_ = false;
      if (raw) {  // press
        deb_ = true;
        press_start_ = cand_since_;
        hold_start_ = cand_since_;
        long_fired_ = false;
        stuck_ = false;
      } else {  // release
        deb_ = false;
        stuck_ = false;
        bool was_ignored = ignore_until_release_;
        ignore_until_release_ = false;
        bool fire = !long_fired_ && !was_ignored;
        long_fired_ = false;
        if (fire) return Gesture::Short;
        return Gesture::None;
      }
    }
  } else {
    cand_active_ = false;  // bounced back
  }
  if (deb_) {
    uint32_t held = (uint32_t)(now - hold_start_);
    if (held >= cfg_.stuck_ms) stuck_ = true;
    // A release that is still being debounced ends the press at its first edge, not at `now`.
    uint32_t ref = (cand_active_ && !cand_level_) ? cand_since_ : now;
    if (!ignore_until_release_ && !long_fired_ && (uint32_t)(ref - press_start_) >= cfg_.long_press_ms) {
      long_fired_ = true;
      return Gesture::Long;
    }
  }
  return Gesture::None;
}

}  // namespace pcr
