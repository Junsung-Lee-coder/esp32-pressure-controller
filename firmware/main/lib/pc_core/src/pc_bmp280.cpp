// pc_bmp280.cpp -- BMP280 보정식 + 비차단 판독기. 힙/지연/Arduino 없음.
#include "pc_bmp280.h"

namespace pc {

const uint32_t Bmp280::kConvMs;
const uint32_t Bmp280::kMeasureTimeoutMs;
const int Bmp280::kResetPolls;
const int Bmp280::kBeginMaxOps;

namespace {

const uint8_t kRegId = 0xD0;
const uint8_t kRegReset = 0xE0;
const uint8_t kRegStatus = 0xF3;
const uint8_t kRegCtrlMeas = 0xF4;
const uint8_t kRegConfig = 0xF5;
const uint8_t kRegData = 0xF7;
const uint8_t kRegCalib = 0x88;
const uint8_t kResetCmd = 0xB6;
const uint8_t kStatusMeasuring = 0x08;
const uint8_t kStatusImUpdate = 0x01;
// osrs_t = x2 (010) | osrs_p = x16 (101) | mode = forced (01)
const uint8_t kCtrlMeasForced = (2u << 5) | (5u << 2) | 1u;
// t_sb = 0 | filter = x2 (001) | spi3w_en = 0
const uint8_t kConfigIir2 = (1u << 2);
const int32_t kAdcSkipped = 0x80000;

// Valid out-of-datasheet-range readings remain usable (original spec section 2.3).
const float kTcMin = -60.0f, kTcMax = 125.0f;

const int64_t kI64Max = 0x7FFFFFFFFFFFFFFFLL;
const int64_t kI64Min = -kI64Max - 1;

inline uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

}  // namespace

bool bmp280ParseCalib(const uint8_t raw[kBmp280CalibBytes], Bmp280Calib* out) {
  if (!raw) return false;
  bool all00 = true, allFF = true;
  for (size_t i = 0; i < kBmp280CalibBytes; i++) {
    if (raw[i] != 0x00) all00 = false;
    if (raw[i] != 0xFF) allFF = false;
  }
  if (all00 || allFF) return false;
  Bmp280Calib c;
  c.T1 = le16(raw + 0);
  c.T2 = (int16_t)le16(raw + 2);
  c.T3 = (int16_t)le16(raw + 4);
  c.P1 = le16(raw + 6);
  c.P2 = (int16_t)le16(raw + 8);
  c.P3 = (int16_t)le16(raw + 10);
  c.P4 = (int16_t)le16(raw + 12);
  c.P5 = (int16_t)le16(raw + 14);
  c.P6 = (int16_t)le16(raw + 16);
  c.P7 = (int16_t)le16(raw + 18);
  c.P8 = (int16_t)le16(raw + 20);
  c.P9 = (int16_t)le16(raw + 22);
  if (c.T1 == 0 || c.P1 == 0) return false;   // P1 == 0 이면 압력식 0 나눗셈
  if (out) *out = c;
  return true;
}

// 데이터시트 bmp280_compensate_T_int32. 곱셈은 64비트로 승격(극단 보정값에서 int32 오버플로 UB 방지:
// 정상 보정값에서는 데이터시트 결과와 비트 동일). 음수 값의 >> 는 산술 시프트(GCC 정의) 가정.
int32_t bmp280CompensateT(const Bmp280Calib& c, int32_t adc_T, int32_t* t_fine) {
  const int64_t t1 = c.T1;
  const int64_t x3 = (int64_t)(adc_T >> 3);
  const int64_t x4 = (int64_t)(adc_T >> 4);
  const int64_t var1 = ((x3 - (t1 * 2)) * (int64_t)c.T2) >> 11;
  const int64_t d = x4 - t1;
  const int64_t var2 = (((d * d) >> 12) * (int64_t)c.T3) >> 14;
  const int64_t tf = var1 + var2;
  if (t_fine) *t_fine = (int32_t)tf;
  return (int32_t)((tf * 5 + 128) >> 8);
}

// 데이터시트 bmp280_compensate_P_int64. 좌측 시프트는 곱셈으로 대체(음수 << 은 C++11 에서 UB, UBSan 검출),
// 극단 값에서 64비트 오버플로가 나는 곳마다 범위 보호 후 false.
bool bmp280CompensateP(const Bmp280Calib& c, int32_t adc_P, int32_t t_fine, uint32_t* q24_8) {
  if (adc_P < 0 || adc_P > 0xFFFFF) return false;
  int64_t var1 = (int64_t)t_fine - 128000;
  if (var1 > (1LL << 22) || var1 < -(1LL << 22)) return false;   // 유효 온도(-40..85 degC)보다 훨씬 넓음
  int64_t var2 = var1 * var1 * (int64_t)c.P6;
  var2 = var2 + (var1 * (int64_t)c.P5) * 131072LL;               // << 17
  var2 = var2 + (int64_t)c.P4 * 34359738368LL;                   // << 35
  var1 = ((var1 * var1 * (int64_t)c.P3) >> 8) + (var1 * (int64_t)c.P2) * 4096LL;   // << 12
  if (c.P1 == 0) return false;
  const int64_t lim1 = kI64Max / (int64_t)c.P1;
  int64_t a = 140737488355328LL + var1;                          // (1 << 47) + var1
  if (a > lim1 || a < -lim1) return false;
  var1 = (a * (int64_t)c.P1) >> 33;
  if (var1 == 0) return false;                                   // 0 나눗셈 방지(데이터시트)
  int64_t p = 1048576 - (int64_t)adc_P;
  const int64_t num = p * 2147483648LL - var2;                   // (p << 31) - var2
  if (num > kI64Max / 3125 || num < kI64Min / 3125) return false;
  p = (num * 3125) / var1;
  if (p > (1LL << 37) || p < -(1LL << 37)) return false;
  var1 = ((int64_t)c.P9 * (p >> 13) * (p >> 13)) >> 25;
  var2 = ((int64_t)c.P8 * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (int64_t)c.P7 * 16;
  if (p < 0 || p > 0xFFFFFFFFLL) return false;
  if (q24_8) *q24_8 = (uint32_t)p;
  return true;
}

// ---------------- Bmp280 ----------------

void Bmp280::clear() {
  bus_ = nullptr;
  addr_ = 0;
  chip_id_ = 0;
  chip_ = Chip::None;
  begun_ = false;
  converting_ = false;
  t_trig_ = 0;
  calib_ = Bmp280Calib();   // 값 초기화 = 전부 0
  seq_ = 0;
  consec_ = 0;
  first_fail_ms_ = 0;
  total_fail_ = 0;
  total_ok_ = 0;
  ops_ = 0;
  last_err_ = Err::None;
}

bool Bmp280::readRegs(uint8_t reg, uint8_t* v, size_t n) {
  ops_++;
  return bus_->writeRead(addr_, &reg, 1, v, n);
}
bool Bmp280::readReg(uint8_t reg, uint8_t* v) { return readRegs(reg, v, 1); }
bool Bmp280::writeReg(uint8_t reg, uint8_t v) {
  const uint8_t b[2] = {reg, v};
  ops_++;
  return bus_->write(addr_, b, 2, true);
}

void Bmp280::fail(uint32_t now_ms, Err e) {
  last_err_ = e;
  converting_ = false;
  total_fail_++;
  if (consec_ == 0) first_fail_ms_ = now_ms;
  consec_++;
}

bool Bmp280::failureBudgetExceeded(uint32_t now_ms, uint32_t max_fail, uint32_t window_ms) const {
  if (consec_ == 0) return false;
  if (consec_ >= max_fail) return true;
  return (uint32_t)(now_ms - first_fail_ms_) >= window_ms;
}

bool Bmp280::begin(I2cBus& bus, uint8_t addr) {
  clear();
  bus_ = &bus;
  addr_ = addr;

  uint8_t id = 0;
  if (!readReg(kRegId, &id)) { last_err_ = Err::Nack; return false; }
  chip_id_ = id;
  if (id == 0x58) chip_ = Chip::Bmp280;
  else if (id == 0x56 || id == 0x57) chip_ = Chip::Bmp280Sample;
  else if (id == 0x60) chip_ = Chip::Bme280;
  else chip_ = Chip::Unknown;
  if (chip_ != Chip::Bmp280 && chip_ != Chip::Bmp280Sample) { last_err_ = Err::ChipId; return false; }

  if (!writeReg(kRegReset, kResetCmd)) { last_err_ = Err::Nack; return false; }
  // 지연 없이 status 를 최대 kResetPolls 번 읽어 im_update 해제 확인. 리셋 직후 NACK 은 "아직"으로 취급.
  bool up = false;
  for (int i = 0; i < kResetPolls; i++) {
    uint8_t st = 0;
    if (readReg(kRegStatus, &st) && (st & kStatusImUpdate) == 0) { up = true; break; }
  }
  if (!up) { last_err_ = Err::ResetTimeout; return false; }

  uint8_t raw[kBmp280CalibBytes];
  if (!readRegs(kRegCalib, raw, kBmp280CalibBytes)) { last_err_ = Err::Nack; return false; }
  if (!bmp280ParseCalib(raw, &calib_)) { last_err_ = Err::Calib; return false; }

  if (!writeReg(kRegConfig, kConfigIir2)) { last_err_ = Err::Nack; return false; }

  begun_ = true;
  last_err_ = Err::None;
  return true;
}

bool Bmp280::trigger(uint32_t now_ms) {
  if (!begun_) { last_err_ = Err::NotReady; return false; }
  if (converting_) { last_err_ = Err::Busy; return false; }
  if (!writeReg(kRegCtrlMeas, kCtrlMeasForced)) { fail(now_ms, Err::Nack); return false; }
  converting_ = true;
  t_trig_ = now_ms;
  return true;
}

bool Bmp280::poll(uint32_t now_ms, Reading* out) {
  if (!begun_ || !converting_) return false;
  const uint32_t el = (uint32_t)(now_ms - t_trig_);
  if (el < kConvMs) return false;                       // I2C 접근 없음

  uint8_t st = 0;
  if (!readReg(kRegStatus, &st)) { fail(now_ms, Err::Nack); return false; }
  if (st & kStatusMeasuring) {
    if (el >= kMeasureTimeoutMs) fail(now_ms, Err::MeasureTimeout);
    return false;
  }

  uint8_t d[6];
  if (!readRegs(kRegData, d, 6)) { fail(now_ms, Err::Nack); return false; }
  const int32_t adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (int32_t)(d[2] >> 4);
  const int32_t adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (int32_t)(d[5] >> 4);
  if (adc_P == kAdcSkipped || adc_T == kAdcSkipped) { fail(now_ms, Err::Skipped); return false; }

  int32_t tfine = 0;
  const int32_t t100 = bmp280CompensateT(calib_, adc_T, &tfine);
  const float tc = (float)t100 / 100.0f;
  uint32_t q = 0;
  if (!bmp280CompensateP(calib_, adc_P, tfine, &q)) { fail(now_ms, Err::Range); return false; }
  const float pa = (float)q / 256.0f;
  if (!(pa > 0.0f) || !(pa - pa == 0.0f) || !(tc >= kTcMin && tc <= kTcMax)) { fail(now_ms, Err::Range); return false; }

  converting_ = false;
  last_err_ = Err::None;
  consec_ = 0;
  first_fail_ms_ = 0;
  total_ok_++;
  seq_++;
  if (out) {
    out->pressure_pa = pa;
    out->temp_c = tc;
    out->seq = seq_;
    out->t_ms = t_trig_ + kConvMs;     // 변환 완료 시각 근사: 늦게 poll 해도 실제보다 새롭게 보이지 않는다
  }
  return true;
}

}  // namespace pc
