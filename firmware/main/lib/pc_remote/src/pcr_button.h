// pc_remote: debounce + short/long press gesture logic for the remote's single button
// (active LOW, internal pull-up). Pure logic; the caller samples the pin and passes now_ms.
#ifndef PCR_BUTTON_H
#define PCR_BUTTON_H

#include <stddef.h>
#include <stdint.h>

namespace pcr {

enum class Gesture : uint8_t { None = 0, Short = 1, Long = 2 };
enum class WakeCause : uint8_t { ColdBoot = 0, ButtonWake = 1 };

struct ButtonConfig {
  uint16_t debounce_ms;       // raw level must be stable this long to be accepted (default 30)
  uint16_t long_press_ms;     // >= this while held => Long, fired at the threshold (default 3000)
  uint32_t stuck_ms;          // held this long (debounced) => stuck() (default 15000)
  bool tap_on_released_wake;  // ButtonWake but already released at first sample => Short (default true)
  ButtonConfig() : debounce_ms(30), long_press_ms(3000), stuck_ms(15000), tap_on_released_wake(true) {}
};

// Which logical XIAO pin carries the button (build-time choice: D3 or D10; same logic).
enum class PinId : uint8_t { D3 = 3, D10 = 10 };
const char* pin_name(PinId p);

class Button {
 public:
  explicit Button(const ButtonConfig& cfg = ButtonConfig());
  // Must be called once before update(). A button that reads pressed on COLD BOOT never generates a
  // gesture (it must be seen released first). After a deep-sleep ButtonWake, a pressed level means
  // "the press that woke us is in progress"; a released level is a tap (if tap_on_released_wake).
  void begin(bool pressed_raw, uint32_t now_ms, WakeCause cause);
  Gesture update(bool pressed_raw, uint32_t now_ms);
  bool pressed() const { return deb_; }   // debounced level
  bool stuck() const { return stuck_; }   // held (or held since boot) >= stuck_ms
  // true when nothing is pending: released, no candidate edge, no gesture in progress
  bool idle() const { return !deb_ && !cand_active_ && !pending_tap_ && !ignore_until_release_; }

 private:
  ButtonConfig cfg_;
  bool deb_;             // debounced pressed
  bool cand_active_;     // raw differs from deb_, waiting to be stable
  bool cand_level_;
  uint32_t cand_since_;
  uint32_t press_start_;
  bool long_fired_;
  bool ignore_until_release_;
  bool pending_tap_;
  bool stuck_;
  uint32_t hold_start_;
};

// Pin abstraction so the D3 and D10 builds share one code path (and tests can fake the pins).
class PinReader {
 public:
  virtual ~PinReader() {}
  virtual bool readLow(PinId pin) = 0;  // true when the pin is electrically LOW (= pressed)
};

class PinButton {
 public:
  PinButton(PinReader& r, PinId pin, const ButtonConfig& cfg = ButtonConfig())
      : r_(r), pin_(pin), btn_(cfg) {}
  void begin(uint32_t now_ms, WakeCause cause) { btn_.begin(r_.readLow(pin_), now_ms, cause); }
  Gesture poll(uint32_t now_ms) { return btn_.update(r_.readLow(pin_), now_ms); }
  PinId pin() const { return pin_; }
  Button& button() { return btn_; }

 private:
  PinReader& r_;
  PinId pin_;
  Button btn_;
};

}  // namespace pcr

#endif
