// pc_maint.h -- R322 maintenance session close-once core (portable, host-tested; used by src/r3_native.h + src/main.cpp).
//
// The separate console maintenance operation (push OTA "r3 ota on/sta/off", panel diagnostics) draws a STOP on the
// maintenance screen. Whoever asks first -- a real tap on the drawn STOP, the physical STOP button, the console "off",
// or expiry -- produces exactly ONE close (closeOta) for the session; later requests for the same session are no-ops.
// A pending boot verification owns its own end (only Why::Done closes it). The drawn STOP and the touch hit test use
// the same rectangle as every UI screen (pc::ui::stopRect()).
#pragma once
#include <stdint.h>
#include <atomic>
#include "pc_ui.h"

namespace pcmaint {

enum class Owner : uint8_t { None = 0, PushOta, PanelDiag, BootVerify };
enum class Why : uint8_t { None = 0, StopTap, PhysicalStop, ConsoleOff, Expired, Done };

class Session {
 public:
  // stops = App::stopRequests() right after the maintenance inhibit was entered (the session's STOP baseline)
  bool open(Owner o, uint32_t stops = 0) {
    if (owner_ != Owner::None || o == Owner::None) return false;
    base_ = stops; why_ = Why::None; taken_ = false; owner_ = o; return true;
  }
  // Radio-task watch: ANY STOP since open (drawn-STOP tap, physical button, console/UI stop) asks for the close.
  void observe(uint32_t stops, bool physical_pressed) {
    if (owner_ != Owner::None && stops != base_) request(physical_pressed ? Why::PhysicalStop : Why::StopTap);
  }
  // Any context may ask; the first eligible request wins.
  void request(Why w) {
    if (owner_ == Owner::None || taken_ || why_ != Why::None || w == Why::None) return;
    if (owner_ == Owner::BootVerify && w != Why::Done) return;
    Why expected=Why::None;why_.compare_exchange_strong(expected,w);
  }
  // The owning task takes the close exactly once per session.
  bool takeClose(Why* w) {
    if (owner_ == Owner::None || taken_ || why_ == Why::None) return false;
    if(taken_.exchange(true)) return false;
    if (w) *w = why_.load();
    return true;
  }
  void finish() { owner_ = Owner::None; why_ = Why::None; taken_ = false; }
  Owner owner() const { return owner_; }
  bool closing() const { return why_ != Why::None; }

 private:
  std::atomic<Owner> owner_{Owner::None};
  std::atomic<Why> why_{Why::None};
  std::atomic<bool> taken_{false};
  std::atomic<uint32_t> base_{0};
};

inline pc::ui::Rect stopRect() { return pc::ui::stopRect(); }
inline bool stopHit(int x, int y) {
  const pc::ui::Rect r = stopRect();
  return x >= r.x && y >= r.y && x < r.x + r.w && y < r.y + r.h;
}

// A press on the drawn STOP while the maintenance screen owns the panel: a physical raw sample with calibrated contact
// (same threshold as the UI) or an emulated Down, inside the shared rectangle.
inline bool stopTouch(const pc::TouchEvent& e) {
  if (e.type == pc::TouchEvent::Raw) { if (!pc::normalContact(e.raw, e.raw_threshold)) return false; }
  else if (e.type != pc::TouchEvent::Down) return false;
  return stopHit(e.x, e.y);
}

}  // namespace pcmaint
