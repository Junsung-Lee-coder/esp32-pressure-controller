// pc_font.cpp
#include "pc_font.h"
#include "../../../assets/font_ko_data.h"   // generated; relative include works in-tree (PlatformIO + host)

namespace pc {

static uint32_t g_missing = 0;
static uint32_t g_last_missing = 0;

uint32_t utf8Next(const char** pp) {
  const unsigned char* p = (const unsigned char*)*pp;
  uint32_t c = p[0];
  if (c == 0) return 0;
  if (c < 0x80) { *pp += 1; return c; }
  int n = 0;
  uint32_t cp = 0, minv = 0;
  if ((c & 0xE0) == 0xC0) { n = 1; cp = c & 0x1F; minv = 0x80; }
  else if ((c & 0xF0) == 0xE0) { n = 2; cp = c & 0x0F; minv = 0x800; }
  else if ((c & 0xF8) == 0xF0) { n = 3; cp = c & 0x07; minv = 0x10000; }
  else { *pp += 1; return 0xFFFD; }
  for (int i = 1; i <= n; i++) {
    if ((p[i] & 0xC0) != 0x80) { *pp += 1; return 0xFFFD; }   // also stops at NUL
    cp = (cp << 6) | (p[i] & 0x3F);
  }
  if (cp < minv || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) { *pp += 1; return 0xFFFD; }
  *pp += n + 1;
  return cp;
}

int utf8Count(const char* s) {
  int n = 0;
  while (utf8Next(&s) != 0) n++;
  return n;
}

static const FontRec& rec(FontId f) {
  return fontdata::kFonts[(unsigned)f < (unsigned)FONT_COUNT ? (unsigned)f : 0u];
}

static int findGlyph(const FontRec& fr, uint32_t cp) {
  if (cp > 0xFFFF) return -1;
  int lo = 0, hi = (int)fr.count - 1;
  while (lo <= hi) {
    int mid = (lo + hi) >> 1;
    uint32_t c = fr.glyphs[mid].cp;
    if (c == cp) return mid;
    if (c < cp) lo = mid + 1; else hi = mid - 1;
  }
  return -1;
}

static Glyph toGlyph(const GlyphRec& g, bool found) {
  Glyph o;
  o.w = g.w; o.h = g.h; o.xoff = g.xoff; o.yoff = g.yoff; o.adv = g.adv; o.found = found;
  o.bits = (g.w && g.h) ? fontdata::kBits + ((uint32_t)g.off_lo | ((uint32_t)g.off_hi << 16)) : nullptr;
  return o;
}

bool fontHas(FontId f, uint32_t cp) { return findGlyph(rec(f), cp) >= 0; }

Glyph fontGlyph(FontId f, uint32_t cp) {
  const FontRec& fr = rec(f);
  int i = findGlyph(fr, cp);
  if (i >= 0) return toGlyph(fr.glyphs[i], true);
  g_missing++;
  g_last_missing = cp;
  int fb = findGlyph(fr, 0x25A1);
  if (fb < 0) { Glyph z; z.bits = nullptr; z.w = z.h = 0; z.xoff = z.yoff = 0; z.adv = (uint8_t)(fr.size / 2); z.found = false; return z; }
  return toGlyph(fr.glyphs[fb], false);
}

int fontSize(FontId f) { return rec(f).size; }
int fontAscent(FontId f) { return rec(f).ascent; }
int fontLineHeight(FontId f) { return rec(f).line_h; }
int fontCenterOff(FontId f) { return rec(f).center_off; }
int fontGlyphCount(FontId f) { return rec(f).count; }
uint32_t fontMissingCount() { return g_missing; }
uint32_t fontLastMissing() { return g_last_missing; }
void fontResetMissing() { g_missing = 0; }

int fontWidth(FontId f, const char* s, int len) {
  if (!s) return 0;
  const char* end = (len >= 0) ? s + len : nullptr;
  int w = 0;
  while ((!end || s < end) && *s) {
    uint32_t cp = utf8Next(&s);
    if (!cp) break;
    w += fontGlyph(f, cp).adv;
  }
  return w;
}

InkBox fontInk(FontId f, const char* s, int len) {
  InkBox b; b.x0 = b.y0 = 0; b.x1 = b.y1 = 0; b.any = false;
  if (!s) return b;
  const char* end = (len >= 0) ? s + len : nullptr;
  int pen = 0;
  while ((!end || s < end) && *s) {
    uint32_t cp = utf8Next(&s);
    if (!cp) break;
    Glyph g = fontGlyph(f, cp);
    if (g.w && g.h) {
      int gx0 = pen + g.xoff, gy0 = g.yoff, gx1 = gx0 + g.w, gy1 = gy0 + g.h;
      if (!b.any) { b.x0 = gx0; b.y0 = gy0; b.x1 = gx1; b.y1 = gy1; b.any = true; }
      else {
        if (gx0 < b.x0) b.x0 = gx0;
        if (gy0 < b.y0) b.y0 = gy0;
        if (gx1 > b.x1) b.x1 = gx1;
        if (gy1 > b.y1) b.y1 = gy1;
      }
    }
    pen += g.adv;
  }
  return b;
}

uint16_t blend565(uint16_t bg, uint16_t fg, uint8_t a) {
  if (a == 0) return bg;
  if (a >= 15) return fg;
  const int rb = (bg >> 11) & 31, gb = (bg >> 5) & 63, bb = bg & 31;
  const int rf = (fg >> 11) & 31, gf = (fg >> 5) & 63, bf = fg & 31;
  const int r = (rb * (15 - a) + rf * a + 7) / 15;
  const int g = (gb * (15 - a) + gf * a + 7) / 15;
  const int b = (bb * (15 - a) + bf * a + 7) / 15;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

int fontDraw(uint16_t* buf, int bw, int bh, int x0, int by, FontId f, const char* s, int len, uint16_t fg) {
  if (!s) return 0;
  const char* end = (len >= 0) ? s + len : nullptr;
  int pen = x0;
  while ((!end || s < end) && *s) {
    uint32_t cp = utf8Next(&s);
    if (!cp) break;
    Glyph g = fontGlyph(f, cp);
    if (g.bits) {
      const int gx = pen + g.xoff, gy = by + g.yoff;
      for (int row = 0; row < g.h; row++) {
        const int py = gy + row;
        if (py < 0 || py >= bh) continue;
        uint16_t* dst = buf + (long)py * bw;
        const long base = (long)row * g.w;
        for (int col = 0; col < g.w; col++) {
          const int px = gx + col;
          if (px < 0 || px >= bw) continue;
          const long k = base + col;
          const uint8_t byte = g.bits[k >> 1];
          const uint8_t a = (k & 1) ? (byte & 0x0F) : (byte >> 4);
          if (a) dst[px] = blend565(dst[px], fg, a);
        }
      }
    }
    pen += g.adv;
  }
  return pen - x0;
}

}  // namespace pc
