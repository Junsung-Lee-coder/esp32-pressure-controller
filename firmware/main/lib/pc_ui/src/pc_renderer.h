// pc_renderer.h -- drawing interface the UI needs from the firmware (LovyanGFX adapter) or HostFb.
// Colors are RGB565 in NATIVE order (R in bits 15..11). If the panel driver wants byte-swapped data,
// that is the adapter's job (LovyanGFX: pushImage(..., swap) or setSwapBytes).
// Contract: every call draws inside 0<=x<width, 0<=y<height (the UI never clips against the panel; the
// HostFb counts violations). blit() pixels are row-major, exactly w*h entries, no stride.
// blit() MUST consume the pixels before returning (the UI immediately reuses its one band buffer).
// Do not enqueue DMA with this pointer unless the adapter waits for completion or copies it into its own DMA buffer.
#pragma once
#include <stdint.h>

namespace pc {

class Renderer {
 public:
  virtual ~Renderer() {}
  virtual int width() const = 0;     // 320
  virtual int height() const = 0;    // 240
  virtual void fillRect(int x, int y, int w, int h, uint16_t rgb565) = 0;
  virtual void blit(int x, int y, int w, int h, const uint16_t* rgb565_rows) = 0;
  // Optional fast paths (defaults use fillRect).
  virtual void hline(int x, int y, int w, uint16_t c) { fillRect(x, y, w, 1, c); }
  virtual void vline(int x, int y, int h, uint16_t c) { fillRect(x, y, 1, h, c); }
  // Called by the UI around each draw pass (tick/begin). Firmware: startWrite()/endWrite() batching.
  virtual void beginDraw() {}
  virtual void endDraw() {}
};

}  // namespace pc
