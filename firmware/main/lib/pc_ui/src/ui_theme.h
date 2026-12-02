// ui_theme.h -- palette, styles, fixed layout constants (8 px grid). Low-glare dark theme.
// Text/background pairs listed in kStyles are checked for contrast >= 7:1 by test/ui (disabled style: >= 4.5:1).
#pragma once
#include <stdint.h>

namespace pc {
namespace ui {

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// ---- palette (RGB565) ----
constexpr uint16_t C_BG = rgb(0xFF,0xFF,0xFF);        // screen background
constexpr uint16_t C_PANEL = rgb(0xFF,0xFF,0xFF);     // cards, dialogs, list rows
constexpr uint16_t C_BTN = rgb(0xE9,0xEF,0xF4);       // buttons / field tiles
constexpr uint16_t C_PRESS = rgb(0xD1,0xE6,0xE8);     // pressed
constexpr uint16_t C_LINE = rgb(0xC6,0xD2,0xDC);      // hairlines / borders
constexpr uint16_t C_GBG = rgb(0xFF,0xFF,0xFF);       // graph background
constexpr uint16_t C_GRID = rgb(0xE0,0xE7,0xED);      // graph grid
constexpr uint16_t C_TEXT = rgb(0x14,0x2C,0x43);      // primary text
constexpr uint16_t C_TEXT2 = rgb(0x31,0x4B,0x62);     // secondary text
constexpr uint16_t C_DIM = rgb(0x53,0x64,0x77);       // disabled text
constexpr uint16_t C_TEAL = rgb(0x00,0x59,0x5E);      // accent (desaturated teal)
constexpr uint16_t C_TEAL_DK = rgb(0xDE,0xEE,0xED);
constexpr uint16_t C_TEAL_TXT = rgb(0x00,0x4C,0x52);
constexpr uint16_t C_AMBER = rgb(0x62,0x45,0x00);     // target line, warnings
constexpr uint16_t C_AMBER_DK = rgb(0xFF,0xF0,0xC2);
constexpr uint16_t C_AMBER_TXT = rgb(0x59,0x40,0x00);
constexpr uint16_t C_STOP = rgb(0xA8, 0x1C, 0x20);      // danger red: STOP and faults only
constexpr uint16_t C_STOP_PRESS = rgb(0x7E, 0x15, 0x19);   // pressed STOP (white text >= 7:1)
constexpr uint16_t C_WHITE = rgb(0xFF, 0xFF, 0xFF);
constexpr uint16_t C_FLT_DK = rgb(0xFF,0xE6,0xE2);
constexpr uint16_t C_FLT_TXT = rgb(0x76,0x17,0x1A);
constexpr uint16_t C_SELECT = rgb(0x00,0x56,0x5D);    // "move/select" outline (white)
constexpr uint16_t C_EDITRED = rgb(0xA8,0x17,0x17);   // "edit" outline (red)
constexpr uint16_t C_DARK = rgb(0xFF,0xFF,0xFF);      // text on accent fill
constexpr uint16_t C_PLINE = C_TEAL;     // pressure trace
constexpr uint16_t C_TARGET = rgb(0x1D,0x4A,0x82);
constexpr uint16_t C_CURSOR = rgb(0x48,0x67,0x78);    // graph sweep cursor

enum StyleId : uint8_t {
  ST_LABEL = 0,     // TEXT on BG
  ST_LABEL2,        // TEXT2 on BG
  ST_WARN,          // amber text on BG
  ST_PLABEL,        // TEXT on PANEL (dialogs / rows)
  ST_PLABEL2,       // TEXT2 on PANEL
  ST_PWARN,         // amber text on PANEL
  ST_BTN,           // TEXT on BTN
  ST_PRIMARY,       // DARK on TEAL
  ST_CHIP,          // TEXT2 on PANEL (neutral chip)
  ST_CHIP_OK,       // teal text on dark teal
  ST_CHIP_WARN,     // amber text on dark amber
  ST_CHIP_ERR,      // light red text on dark red (faults)
  ST_CHIP_RUN,      // DARK on TEAL
  ST_STOP,          // WHITE on STOP red
  ST_ROW,           // TEXT on PANEL, list rows
  ST_FIELD,         // TEXT on BTN, value tiles
  ST_TOAST,         // amber on dark amber
  ST_BAR,           // track/fill bar
  ST_NUM,           // numerals TEXT on BG
  ST_NUM_WARN,      // numerals amber on BG
  ST_GRAPH,         // graph canvas
  // Home-only styles: ordinary information stays quiet; active/danger states stand out.
  ST_HOME_QUIET,
  ST_HOME_OK,
  ST_HOME_WARN,
  ST_HOME_ERR,
  ST_HOME_NAV,
  ST_HOME_ACTIVE,
  ST_HOME_TARGET,
  ST_FLAT_ROW, ST_CIRCLE, ST_OPEN_FIELD, ST_OUTLINE, ST_NAV, ST_BROWSER, ST_SMALL, ST_RULE, ST_FORM_FIELD, ST_SEGMENT,
  ST_COUNT
};

struct Style { uint16_t fg, bg, border; };

static const Style kStyles[ST_COUNT] = {
    {C_TEXT, C_BG, C_BG},          // ST_LABEL
    {C_TEXT2, C_BG, C_BG},         // ST_LABEL2
    {C_AMBER_TXT, C_BG, C_BG},     // ST_WARN
    {C_TEXT, C_PANEL, C_PANEL},    // ST_PLABEL
    {C_TEXT2, C_PANEL, C_PANEL},   // ST_PLABEL2
    {C_AMBER_TXT, C_PANEL, C_PANEL},   // ST_PWARN
    {C_TEXT, C_BTN, C_LINE},       // ST_BTN
    {C_DARK, C_TEAL, C_TEAL},      // ST_PRIMARY
    {C_TEXT2, C_PANEL, C_LINE},    // ST_CHIP
    {C_TEAL_TXT, C_TEAL_DK, C_TEAL_DK},      // ST_CHIP_OK
    {C_AMBER_TXT, C_AMBER_DK, C_AMBER_DK},   // ST_CHIP_WARN
    {C_FLT_TXT, C_FLT_DK, C_FLT_DK},         // ST_CHIP_ERR
    {C_DARK, C_TEAL, C_TEAL},      // ST_CHIP_RUN
    {C_WHITE, C_STOP, C_STOP},     // ST_STOP
    {C_TEXT, C_PANEL, C_LINE},     // ST_ROW
    {C_TEXT, C_BTN, C_LINE},       // ST_FIELD
    {C_AMBER_TXT, C_AMBER_DK, C_AMBER}, // ST_TOAST
    {C_TEAL, C_PANEL, C_LINE},     // ST_BAR  (fg = fill)
    {C_TEXT, C_BG, C_BG},          // ST_NUM
    {C_AMBER_TXT, C_BG, C_BG},     // ST_NUM_WARN
    {C_TEXT2, C_GBG, C_LINE},      // ST_GRAPH
    {C_TEXT2, C_BG, C_BG},         // ST_HOME_QUIET
    {C_PLINE, C_BG, C_BG},      // ST_HOME_OK
    {C_AMBER_TXT, C_BG, C_BG},     // ST_HOME_WARN
    {C_FLT_TXT, C_FLT_DK, C_FLT_DK}, // ST_HOME_ERR: fault action / invalid current
    {C_TEXT, C_BTN, C_BTN},    // ST_HOME_NAV: low-contrast surface, no outline
    {C_TEAL_TXT, C_TEAL_DK, C_TEAL_DK}, // ST_HOME_ACTIVE: Run/Jog / remote ARMED
    {C_TARGET, C_BG, C_BG},         // ST_HOME_TARGET
    {C_TEXT, C_BG, C_LINE},        // ST_FLAT_ROW: bottom rule + chevron, no card outline
    {C_TEXT, C_BTN, C_BTN},        // ST_CIRCLE: compact circular target steppers
    {C_TEXT, C_BG, C_BG},          // ST_OPEN_FIELD: quiet label/value + teal underline
    {C_TEAL_TXT, C_BG, C_TEAL},    // ST_OUTLINE: deliberate primary hold, not solid tile
    {C_TEXT, C_BG, C_BG},          // ST_NAV: unboxed header chevron
    {C_TEXT, C_BG, C_LINE},        // ST_BROWSER: flat file rows with icon/disclosure
    {C_TEXT, C_BG, C_LINE},        // ST_SMALL: compact visual within 32px hit region
    {C_TEXT, C_LINE, C_LINE},      // ST_RULE: one-pixel hairline
    {C_TEXT, C_BG, C_LINE},        // ST_FORM_FIELD: underlined aligned form, no card
    {C_TEXT, C_BG, C_LINE},        // ST_SEGMENT: visible direction choices
};

// Disabled controls: dim text on the plain panel/button color (>= 4.5:1, exempt from the 7:1 body rule).
constexpr uint16_t C_DIS_FG = C_DIM;

// ---- fixed layout (8 px grid) ----
constexpr int kScreenW = 320;
constexpr int kScreenH = 240;
constexpr int kHeaderH = 32;
constexpr int kStopX = 200, kStopY = 196, kStopW = 112, kStopH = 36;   // identical on every screen/modal
constexpr int kFooterY = 196;                                          // approved footer: y=196, h=36; STOP starts at x=200
constexpr int kBtnH = 36;
constexpr int kHoldMs = 600;           // hold-to-start duration
constexpr int kJogTouchFreshMs = 150;  // Main113 held valve jog: newest contact sample of the touch at most this old (input task: 10 ms)
constexpr int kBandPx = 4096;          // shared compose buffer (RGB565 px)
constexpr int kJogMs = 200;            // jog pulse request (clamped to settings.jog_max_ms)
constexpr int kToastMs = 2600;

}  // namespace ui
}  // namespace pc
