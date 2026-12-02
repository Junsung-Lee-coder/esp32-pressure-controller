// pc_slot.h -- identity and classification of the OTHER application slot for the manual 펌웨어 버전 selection.
// Portable (no SDK): the native reader supplies the facts; the UI and App only read the result through ConnView.
//  * An otadata state is never trusted alone: a VALID entry over a partial/foreign image is Unusable.
//  * The in-image identity rules are the installer's: "PC-PRODUCT-VERSION:<label>\0" exactly once (a bare prefix is the
//    installer's own pattern buffer and is not a marker) and the exact board/profile binding (with its NUL) exactly once.
//  * Nothing here writes anything; it only classifies bytes and states.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace pcslot {

enum class ImgState : uint8_t { Unknown = 0, NoEntry, New, Pending, Valid, Invalid, Aborted, Undefined };
enum class SlotClass : uint8_t { Unknown = 0, Valid, NoRecord, Excluded, Unusable };
// ConnView::slot_scan
enum class ScanPhase : uint8_t { NotRun = 0, Reading, Ready, Switching, SwitchFailed };

static const size_t kLabelMax = 23;   // ConnView label buffers are 24 bytes
static const char kMarkerPrefix[] = "PC-PRODUCT-VERSION:";
static const char kShortPrefix[] = "ESP32-PC-";

struct SlotFacts {
  bool geometry_ok = false, image_ok = false, chip_ok = false, idf_ok = false;
  uint16_t marker_count = 0, binding_count = 0;
  ImgState state = ImgState::Unknown;
  char label[kLabelMax + 1] = {0};
};

inline SlotClass classify(const SlotFacts& f) {
  if (!f.geometry_ok || !f.image_ok || !f.chip_ok || !f.idf_ok || f.marker_count != 1 || f.binding_count != 1 || !f.label[0])
    return SlotClass::Unusable;
  switch (f.state) {
    case ImgState::Valid: return SlotClass::Valid;
    case ImgState::Undefined: case ImgState::NoEntry: case ImgState::New: case ImgState::Pending: return SlotClass::NoRecord;
    case ImgState::Invalid: case ImgState::Aborted: return SlotClass::Excluded;
    default: return SlotClass::Unusable;
  }
}
// The installer's rule (src/r3_native.h OtaFlash::finish): a 6-character prefix, so "v4.4.7-dirty" is accepted.
inline bool idfOk(const char* idf) { return idf && !strncmp(idf, "v4.4.7", 6); }
inline bool labelChar(uint8_t c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '.' || c == '_' || c == '-';
}
inline bool labelOk(const char* s, size_t n) {
  if (!s || n < 1 || n > kLabelMax) return false;
  for (size_t i = 0; i < n; ++i) if (!labelChar((uint8_t)s[i])) return false;
  return true;
}
// "ESP32-PC-v0.1.12" -> "v0.1.12" (true). Any other label is copied unchanged, bounded by cap (false).
inline bool shortLabel(const char* label, char* out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0;
  if (!label) return false;
  const size_t p = sizeof(kShortPrefix) - 1;
  const bool strip = !strncmp(label, kShortPrefix, p) && label[p];
  const char* s = strip ? label + p : label;
  size_t n = strlen(s); if (n > cap - 1) n = cap - 1;
  memcpy(out, s, n); out[n] = 0;
  return strip;
}

// Bounded KMP matcher over a NUL-terminated pattern; `with_nul` also requires the terminating NUL byte.
class Matcher {
 public:
  static const size_t kMax = 96;
  bool init(const char* pat, bool with_nul) {
    n_ = pat ? strlen(pat) + (with_nul ? 1 : 0) : 0; m_ = 0;
    if (!n_ || n_ > kMax) { n_ = 0; return false; }
    memcpy(p_, pat, n_);   // includes the NUL when with_nul
    fail_[0] = 0;
    for (size_t i = 1, k = 0; i < n_; ++i) {
      while (k && p_[i] != p_[k]) k = fail_[k - 1];
      if (p_[i] == p_[k]) ++k;
      fail_[i] = (uint8_t)k;
    }
    return true;
  }
  // true when this byte completes one occurrence
  bool step(uint8_t c) {
    if (!n_) return false;
    while (m_ && c != (uint8_t)p_[m_]) m_ = fail_[m_ - 1];
    if (c == (uint8_t)p_[m_]) ++m_;
    if (m_ == n_) { m_ = fail_[m_ - 1]; return true; }
    return false;
  }
 private:
  char p_[kMax] = {0};
  uint8_t fail_[kMax] = {0};
  size_t n_ = 0, m_ = 0;
};

// Streams an image once (any chunking) and counts well-formed product markers and exact bindings.
class MarkerScan {
 public:
  explicit MarkerScan(const char* binding) { prefix_.init(kMarkerPrefix, false); binding_.init(binding, true); }
  void feed(const uint8_t* p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
      const uint8_t c = p[i];
      if (capturing_) {
        if (c == 0) {
          if (len_ >= 1) { if (!markers_) { memcpy(label_, cur_, len_); label_[len_] = 0; } if (markers_ < 0xFFFF) ++markers_; }
          capturing_ = false;
        } else if (labelChar(c) && len_ < kLabelMax) {
          cur_[len_++] = (char)c;
        } else {
          capturing_ = false;
        }
      }
      if (binding_.step(c) && bindings_ < 0xFFFF) ++bindings_;
      if (prefix_.step(c)) { capturing_ = true; len_ = 0; }   // a new prefix restarts any capture
    }
  }
  uint16_t markers() const { return markers_; }
  uint16_t bindings() const { return bindings_; }
  const char* label() const { return label_; }
 private:
  Matcher prefix_, binding_;
  bool capturing_ = false;
  size_t len_ = 0;
  char cur_[kLabelMax + 1] = {0};
  char label_[kLabelMax + 1] = {0};
  uint16_t markers_ = 0, bindings_ = 0;
};

}  // namespace pcslot
