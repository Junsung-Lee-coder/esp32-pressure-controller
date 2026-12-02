// ui_numfmt.h -- R322 numeric text for the settings editors and the keypad (pure, host-testable, no heap).
//  * Fixed decimals 0..15 without "-0" (fmtDecimals).
//  * float32 coefficient/model fields use kDecSig9: fixed-decimal text with 9 significant digits, trailing zeros trimmed.
//    9 significant digits always round-trip a float32, so the shown text typed back on the keypad yields the identical
//    float bits (1e-6f -> "0.000000999999997", 0.0001f -> "0.0000999999975", 20.30827f -> "20.3082695").
//  * fmtShortest: the shortest fixed-decimal text that still parses back to the same float (range bounds, step labels).
//  * kpParseText: the ONE parser behind Ui::keypadParse (optional '-', digits, one '.'), exact float comparison against
//    the field bounds (no absolute tolerance that would admit 0 for a 1e-6 minimum).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

namespace pc {
namespace ui {

static const uint8_t kDecSig9 = 0x80;   // EditSpec::decimals / GuiParameter::decimals flag
static const int kKpMaxChars = 20;      // typed characters in coefficient mode (sign, digits, '.'); kp_buf_ holds 32
static const int kKpMaxDec = 15;        // decimals reachable in coefficient mode (1e-6f at 9 significant digits)
static const int kKpPlainChars = 10;    // unchanged limit of the ordinary fixed-decimal fields

inline bool decIsSig(int dec) { return (dec & kDecSig9) != 0; }
inline int decPlain(int dec) { return decIsSig(dec) ? 0 : dec; }

inline bool numFinite(float v) { return v == v && v > -1e30f && v < 1e30f; }

// decimal exponent of |v| as printed with 9 significant digits ("%.8e")
inline int numExp10(double a) {
  char b[40];
  snprintf(b, sizeof(b), "%.8e", a < 0 ? -a : a);
  const char* e = strchr(b, 'e');
  return e ? atoi(e + 1) : 0;
}

inline void numTrimZeros(char* s) {
  char* dot = strchr(s, '.');
  if (!dot) return;
  char* end = s + strlen(s);
  while (end > dot + 1 && end[-1] == '0') *--end = 0;
  if (end == dot + 1) *dot = 0;
}

inline void numNoNegZero(char* s) {
  if (s[0] != '-') return;
  for (const char* p = s + 1; *p; p++) if (*p >= '1' && *p <= '9') return;
  memmove(s, s + 1, strlen(s));
}

// fixed decimals 0..15
inline void fmtDecimals(char* out, int cap, float v, int dec) {
  if (cap <= 0) return;
  if (!numFinite(v) || v > 1e9f || v < -1e9f) { snprintf(out, (size_t)cap, "--"); return; }
  if (dec < 0) dec = 0;
  if (dec > kKpMaxDec) dec = kKpMaxDec;
  if (dec <= 9) {   // integer path (half away from zero on the float's exact value), identical to the historic fmtFixed for dec<=3
    int64_t scale = 1;
    for (int i = 0; i < dec; i++) scale *= 10;
    const bool neg = v < 0;
    const double a = neg ? -(double)v : (double)v;
    const int64_t sc = (int64_t)(a * (double)scale + 0.5);
    const char* sign = (neg && sc) ? "-" : "";
    if (dec == 0) snprintf(out, (size_t)cap, "%s%lld", sign, (long long)sc);
    else snprintf(out, (size_t)cap, "%s%lld.%0*lld", sign, (long long)(sc / scale), dec, (long long)(sc % scale));
    return;
  }
  snprintf(out, (size_t)cap, "%.*f", dec, (double)v);
  numNoNegZero(out);
}

inline int sig9Decimals(float v) {
  if (v == 0) return 0;
  int d = 8 - numExp10((double)v);
  if (d < 0) d = 0;
  if (d > 20) d = 20;
  return d;
}

// 9 significant digits, fixed decimal, trailing zeros trimmed
inline void fmtSig9(char* out, int cap, float v) {
  if (cap <= 0) return;
  if (!numFinite(v) || v > 1e9f || v < -1e9f) { snprintf(out, (size_t)cap, "--"); return; }
  if (v == 0) { snprintf(out, (size_t)cap, "0"); return; }
  snprintf(out, (size_t)cap, "%.*f", sig9Decimals(v), (double)v);
  numTrimZeros(out);
  numNoNegZero(out);
}

inline void fmtNum(char* out, int cap, float v, int dec) {
  if (decIsSig(dec)) fmtSig9(out, cap, v); else fmtDecimals(out, cap, v, dec);
}

enum KpErr : uint8_t { KP_OK = 0, KP_EMPTY, KP_FORM, KP_NEG, KP_DECN, KP_RANGE, KP_QUANT };

// Fixed-notation decimal text -> nearest float (mantissa as integer, one correctly rounded division).
inline int kpScan(const char* s, bool* neg, uint64_t* mant, int* nd, int* digits) {
  *neg = false; *mant = 0; *nd = 0; *digits = 0;
  if (!s || !*s) return KP_EMPTY;
  if (*s == '-') { *neg = true; s++; }
  bool dot = false;
  int sig = 0;
  for (; *s; s++) {
    if (*s == '.') { if (dot) return KP_FORM; dot = true; continue; }
    if (*s < '0' || *s > '9') return KP_FORM;
    (*digits)++;
    if (sig < 19) { *mant = *mant * 10 + (uint64_t)(*s - '0'); if (*mant) sig++; if (dot) (*nd)++; }
    else if (!dot) return KP_FORM;      // > 19 significant integer digits: never a valid field value
    // else: fraction digits beyond 19 significant are below float resolution and ignored
  }
  if (*digits == 0) return KP_FORM;
  return KP_OK;
}

inline double kpValue(uint64_t mant, int nd, bool neg) {
  double p = 1;
  for (int i = 0; i < nd; i++) p *= 10.0;     // exact for nd <= 22
  double v = (double)mant / p;
  return neg ? -v : v;
}

// The keypad commit parser. maxDec: decimals the field accepts (kKpMaxDec in coefficient mode).
inline int kpParseText(const char* s, int maxDec, float minv, float maxv, float quant, float* out) {
  bool neg; uint64_t mant; int nd, digits;
  const int r = kpScan(s, &neg, &mant, &nd, &digits);
  if (r != KP_OK) return r;
  // decimals typed (including trailing zeros) count against the field's precision
  int typedDec = 0;
  { const char* d = strchr(s, '.'); if (d) typedDec = (int)strlen(d + 1); }
  if (neg && minv >= 0 && mant != 0) return KP_NEG;
  if (typedDec > maxDec) return KP_DECN;
  const double dv = kpValue(mant, nd, neg && mant != 0);
  const float f = (float)dv;
  if (!(f >= minv) || !(f <= maxv)) return KP_RANGE;   // exact float bounds: 0 is not >= 1e-6f
  if (quant > 0) {
    const double q = quant;
    const double rr = fmod(fabs(dv), q);
    if (rr > 1e-6 && q - rr > 1e-6) return KP_QUANT;
  }
  *out = f;
  return KP_OK;
}

// the shortest fixed-decimal text (<= 9 significant digits) that parses back to exactly v
inline void fmtShortest(char* out, int cap, float v) {
  if (cap <= 0) return;
  if (!numFinite(v) || v > 1e9f || v < -1e9f) { snprintf(out, (size_t)cap, "--"); return; }
  if (v == 0) { snprintf(out, (size_t)cap, "0"); return; }
  const int e = numExp10((double)v);
  char b[48];
  for (int p = 1; p <= 9; p++) {
    int d = (p - 1) - e;
    if (d < 0) d = 0;
    if (d > 20) d = 20;
    snprintf(b, sizeof(b), "%.*f", d, (double)v);
    bool neg; uint64_t mant; int nd, digits;
    if (kpScan(b, &neg, &mant, &nd, &digits) == KP_OK && (float)kpValue(mant, nd, neg) == v) {
      numTrimZeros(b); numNoNegZero(b);
      snprintf(out, (size_t)cap, "%s", b);
      return;
    }
  }
  fmtSig9(out, cap, v);
}

// ---- Main118 cmH2O display / entry boundary. Every pressure stays canonical mmH2O (RAM, records, programs, console, controller);
// only text crosses the boundary, by moving the decimal point of the EXISTING mm text one place (never a float multiply/divide):
//  display  mm text -> cm text: "300" -> "30.0", "1234.5" -> "123.45", "-5" -> "-0.5", "0" -> "0.0" (no "-0.0"), "10000" -> "1000.0"
//  entry    cm text -> mm text: "30.0" -> "300", "123.45" -> "1234.5", "0.5" -> "5", "1000.00" -> "10000.0"; the mm text then goes
//           through the unchanged kpParseText, so typing the cm text gives the identical float32 bits typing the mm text gave before.
// cm decimals are mm decimals + 1, so each value shown before has exactly one cm text. Malformed text ("--") is left unchanged.
inline bool numSplit(const char* s, bool* neg, const char** ip, int* il, const char** fp, int* fl, bool* dot) {
  *neg = false; *dot = false; *fl = 0; *fp = "";
  if (*s == '-') { *neg = true; s++; }
  *ip = s; *il = 0;
  while (s[*il] >= '0' && s[*il] <= '9') (*il)++;
  const char* r = s + *il;
  if (*r == '.') { *dot = true; *fp = r + 1; while ((*fp)[*fl] >= '0' && (*fp)[*fl] <= '9') (*fl)++; r = *fp + *fl; }
  return *r == 0 && (*il + *fl) > 0;
}
inline void textMmToCm(char* s) {
  bool neg, dot; const char *ip, *fp; int il, fl;
  if (!numSplit(s, &neg, &ip, &il, &fp, &fl, &dot)) return;
  char in[32], fr[32]; int ni = 0, nf = 0;
  if (il + fl + 2 >= (int)sizeof(in)) return;
  for (int k = 0; k < il - 1; k++) in[ni++] = ip[k];
  fr[nf++] = il > 0 ? ip[il - 1] : '0';
  for (int k = 0; k < fl; k++) fr[nf++] = fp[k];
  int lead = 0; while (lead < ni - 1 && in[lead] == '0') lead++;
  if (ni == 0) { in[0] = '0'; ni = 1; lead = 0; }
  bool zero = true; for (int k = lead; k < ni; k++) if (in[k] != '0') zero = false; for (int k = 0; k < nf; k++) if (fr[k] != '0') zero = false;
  int o = 0; char out[48];
  if (neg && !zero) out[o++] = '-';
  for (int k = lead; k < ni; k++) out[o++] = in[k];
  out[o++] = '.'; for (int k = 0; k < nf; k++) out[o++] = fr[k];
  out[o] = 0;
  memcpy(s, out, (size_t)o + 1);
}
inline bool textCmToMm(const char* s, char* out, int cap) {
  bool neg, dot; const char *ip, *fp; int il, fl;
  if (!s || !numSplit(s, &neg, &ip, &il, &fp, &fl, &dot) || il + fl + 4 > cap) return false;
  char in[40]; int ni = 0;
  for (int k = 0; k < il; k++) in[ni++] = ip[k];
  in[ni++] = fl > 0 ? fp[0] : '0';
  int lead = 0; while (lead < ni - 1 && in[lead] == '0') lead++;
  int o = 0;
  if (neg) out[o++] = '-';
  for (int k = lead; k < ni; k++) out[o++] = in[k];
  if (fl > 1) { out[o++] = '.'; for (int k = 1; k < fl; k++) out[o++] = fp[k]; }
  out[o] = 0;
  return true;
}
inline void fmtCm(char* out, int cap, float mm, int mmDec) { fmtDecimals(out, cap, mm, mmDec); textMmToCm(out); }
// range bounds / step captions: shortest mm text, then cm, trailing zeros trimmed ("10000" -> "1000", "1" -> "0.1", "25" -> "2.5")
inline void fmtCmShortest(char* out, int cap, float mm) { fmtShortest(out, cap, mm); textMmToCm(out); numTrimZeros(out); numNoNegZero(out); }

}  // namespace ui
}  // namespace pc
