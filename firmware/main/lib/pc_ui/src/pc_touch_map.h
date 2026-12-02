// pc_touch_map.h -- the uncalibrated XPT2046 default map and the single raw -> screen mapping used by src/main.cpp
// Touch::sample() (and by the HOST tests, so they exercise the production function).  A stored calibration record or a
// legacy "affine" blob always replaces the default; this only decides where an UNCALIBRATED touch lands.
//
// Raw domain: main.cpp reads raw.x with XPT2046 command 0xD0 (A2..A0 = 101) and raw.y with 0x90 (A2..A0 = 001).
// PaulStoffregen/XPT2046_Touchscreen (the library of the ESP32-2432S028 reference examples, same CS 33 / IRQ 36 / MOSI 32 /
// MISO 39 / CLK 25 pins) averages the 0x91 results into its "x" and the 0xD1/0xD0 results into its "y", i.e. library x == raw.y and
// library y == raw.x here; its setRotation(3) is xraw = 4095 - x, yraw = 4095 - y.  The ST7789 build draws with LovyanGFX
// setRotation(3), so an uncalibrated screen x falls with raw.y and screen y falls with raw.x.  An actual TouchStore record saved by
// this firmware's own calibration on an ESP32-2432S028/ST7789 board has that same axis swap and both signs
// (x ~ -0.099*raw.y + 370, y ~ -0.073*raw.x + 255).  The default keeps the former nominal raw span 250..3850 per axis; it is an
// orientation-correct starting point, not a calibration.
#pragma once
#include <math.h>
#include <stdint.h>

namespace pc {

#if defined(PANEL_ST7789)
// x = 320*(3850 - raw.y)/3600,  y = 240*(3850 - raw.x)/3600
static const float kTouchDefaultMap[6] = {0.0f, -320.0f / 3600.0f, 320.0f * 3850.0f / 3600.0f,
                                          -240.0f / 3600.0f, 0.0f, 240.0f * 3850.0f / 3600.0f};
#else
// ILI9341 (rotation 1) build: the former default, unchanged (no hardware evidence for that variant in this repair).
static const float kTouchDefaultMap[6] = {320.0f / 3600.0f, 0.0f, -320.0f * 250.0f / 3600.0f,
                                          0.0f, 240.0f / 3600.0f, -240.0f * 250.0f / 3600.0f};
#endif

// x = m0*rx + m1*ry + m2, y = m3*rx + m4*ry + m5, rounded and clamped to the 320x240 renderer (same arithmetic as before).
inline void touchMapToScreen(const float m[6], int rx, int ry, int16_t* x, int16_t* y) {
  const long sx = lroundf(m[0] * rx + m[1] * ry + m[2]), sy = lroundf(m[3] * rx + m[4] * ry + m[5]);
  *x = (int16_t)(sx < 0 ? 0 : (sx > 319 ? 319 : sx));
  *y = (int16_t)(sy < 0 ? 0 : (sy > 239 ? 239 : sy));
}

}  // namespace pc
