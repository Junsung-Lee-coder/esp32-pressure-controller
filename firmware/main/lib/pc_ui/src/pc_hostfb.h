// pc_hostfb.h -- host-side RGB565 framebuffer implementing Renderer (tests + preview tool). Not used by firmware.
// Counts drawn pixels / calls per frame so the redraw budget can be asserted, and flags out-of-range drawing.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "pc_renderer.h"

namespace pc {

class HostFb : public Renderer {
 public:
  static const int W = 320, H = 240;
  uint16_t px[W * H];
  uint32_t max_call_px;    // largest single fill/blit (pixels) since resetCounters()
  uint32_t drawn;          // sum of w*h over all fill/blit calls since resetCounters()
  uint32_t changed;        // pixels whose value actually changed
  uint32_t calls, fills, blits;
  uint32_t violations;     // out-of-bounds / negative-size draws
  uint32_t outside_bracket;   // draw calls issued outside beginDraw()/endDraw()
  uint32_t brackets;
  int depth;

  HostFb() { clear(0); resetCounters(); outside_bracket = 0; brackets = 0; depth = 0; violations = 0; }

  void clear(uint16_t c) { for (int i = 0; i < W * H; i++) px[i] = c; }
  void resetCounters() { drawn = changed = calls = fills = blits = 0; max_call_px = 0; }
  int width() const override { return W; }
  int height() const override { return H; }
  void beginDraw() override { depth++; brackets++; }
  void endDraw() override { if (depth > 0) depth--; }

  void fillRect(int x, int y, int w, int h, uint16_t c) override {
    calls++; fills++;
    if (!depth) outside_bracket++;
    if (w <= 0 || h <= 0 || x < 0 || y < 0 || x + w > W || y + h > H) { violations++; return; }
    drawn += (uint32_t)(w * h);
    if ((uint32_t)(w * h) > max_call_px) max_call_px = (uint32_t)(w * h);
    for (int yy = y; yy < y + h; yy++)
      for (int xx = x; xx < x + w; xx++) { uint16_t& p = px[yy * W + xx]; if (p != c) { p = c; changed++; } }
  }
  void blit(int x, int y, int w, int h, const uint16_t* src) override {
    calls++; blits++;
    if (!depth) outside_bracket++;
    if (!src || w <= 0 || h <= 0 || x < 0 || y < 0 || x + w > W || y + h > H) { violations++; return; }
    drawn += (uint32_t)(w * h);
    if ((uint32_t)(w * h) > max_call_px) max_call_px = (uint32_t)(w * h);
    for (int yy = 0; yy < h; yy++)
      for (int xx = 0; xx < w; xx++) { uint16_t& p = px[(y + yy) * W + x + xx]; const uint16_t c = src[yy * w + xx]; if (p != c) { p = c; changed++; } }
  }

  uint64_t hash() const {
    uint64_t h = 1469598103934665603ULL;
    const uint8_t* b = (const uint8_t*)px;
    for (size_t i = 0; i < sizeof(px); i++) { h ^= b[i]; h *= 1099511628211ULL; }
    return h;
  }
  uint16_t at(int x, int y) const { return px[y * W + x]; }
  static void toRgb(uint16_t c, uint8_t* r, uint8_t* g, uint8_t* b) {
    const int r5 = (c >> 11) & 31, g6 = (c >> 5) & 63, b5 = c & 31;
    *r = (uint8_t)((r5 << 3) | (r5 >> 2)); *g = (uint8_t)((g6 << 2) | (g6 >> 4)); *b = (uint8_t)((b5 << 3) | (b5 >> 2));
  }
  bool writePpm(const char* path) const {
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) { uint8_t c[3]; toRgb(px[i], &c[0], &c[1], &c[2]); fwrite(c, 1, 3, f); }
    fclose(f);
    return true;
  }
};

}  // namespace pc
