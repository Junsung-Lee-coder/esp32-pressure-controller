// pc_bmp280.h -- Bosch BMP280 드라이버: 순수 보정식 + 비차단 I2C 판독 상태기계.
// Arduino 헤더 없음, 힙 없음, 지연 없음(시간은 호출자가 now_ms 로 공급). C++11.
// 한 인스턴스 = 센서 1개(주소 0x76/0x77). 한 인스턴스는 단일 태스크에서만 호출한다
// (버스 공유 시 어댑터의 뮤텍스가 트랜잭션을 직렬화).
//
// 사용 순서(센서 태스크):
//   begin()  -> (루프) trigger(now) -> (2~5 ms 간격) poll(now,&r) ... 새 값이면 true
//   실패 누적은 consecutiveFailures()/firstFailureMs()/failureBudgetExceeded() 로 엔진이 판정.
#pragma once
#include "pc_i2c.h"

namespace pc {

// ---------- 순수 보정 (데이터시트 3.11.3, 32/64비트 정수 루틴) ----------
struct Bmp280Calib {
  uint16_t T1;
  int16_t T2, T3;
  uint16_t P1;
  int16_t P2, P3, P4, P5, P6, P7, P8, P9;
};
static const size_t kBmp280CalibBytes = 24;      // 0x88..0x9F

// 24 바이트(LE) 해석. 전부 0x00 / 전부 0xFF / T1==0 / P1==0 이면 false (out 불변).
bool bmp280ParseCalib(const uint8_t raw[kBmp280CalibBytes], Bmp280Calib* out);
// 온도: 0.01 degC 단위 반환(5123 = 51.23 degC), t_fine 출력. 중간값은 64비트(오버플로 UB 없음).
int32_t bmp280CompensateT(const Bmp280Calib& c, int32_t adc_T, int32_t* t_fine);
// 압력: Q24.8 Pa (24674867 = 96386.2 Pa) 를 *q24_8 에 반환. 수치적으로 무효(0 나눗셈/범위 초과)면 false.
bool bmp280CompensateP(const Bmp280Calib& c, int32_t adc_P, int32_t t_fine, uint32_t* q24_8);

// ---------- 판독 상태기계 ----------
class Bmp280 {
 public:
  enum class Chip : uint8_t { None = 0, Bmp280 = 1, Bmp280Sample = 2, Bme280 = 3, Unknown = 4 };
  enum class Err : uint8_t {
    None = 0,
    Nack,            // I2C 트랜잭션 실패
    ChipId,          // 칩 ID 불일치 (chip() 로 BME280 등 구분)
    ResetTimeout,    // 소프트 리셋 후 im_update 가 안 풀림
    Calib,           // 보정값이 전부 0x00/0xFF 이거나 T1/P1 == 0
    MeasureTimeout,  // 측정 비트가 100 ms 넘게 안 풀림
    Skipped,         // adc == 0x80000 (측정 생략/무효)
    Range,           // 보정 결과가 비정상(압력 비양수/비유한 또는 온도 -60..125 degC 밖; 데이터시트 압력 범위만으로 거부하지 않음)
    Busy,            // 변환 중 trigger() (실패로 세지 않음)
    NotReady         // begin() 성공 전
  };
  struct Reading {
    float pressure_pa;   // 절대 압력 Pa
    float temp_c;
    uint32_t seq;        // 1 부터, 새 값마다 +1
    uint32_t t_ms;       // 변환 완료 시각 근사 = trigger 시각 + kConvMs (poll 이 늦어도 앞당기지 않음)
  };

  // 시간 상수 (ms). 데이터시트 최대 변환 43.2 ms (x2 온도 + x16 압력).
  static const uint32_t kConvMs = 40;          // trigger 후 이 시간 전에는 I2C 접근 안 함
  static const uint32_t kMeasureTimeoutMs = 100;  // 측정 비트 정체 한계
  static const int kResetPolls = 50;           // begin() 리셋 대기: status 읽기 최대 횟수 (지연 없음)
  // 트랜잭션 상한: begin <= kBeginMaxOps, trigger == 1, poll <= 2
  static const int kBeginMaxOps = 3 + kResetPolls + 1;

  Bmp280() { clear(); }

  // 칩 ID 확인(0x58 BMP280, 0x56/0x57 샘플 허용, 0x60 BME280 은 false + chip()==Bme280),
  // 소프트 리셋(0xB6) + 상태 폴링(상한 kResetPolls), 보정 읽기/검증, IIR x2 설정.
  bool begin(I2cBus& bus, uint8_t addr);
  bool ready() const { return begun_; }

  // forced 모드 변환 시작: ctrl_meas = osrs_t x2, osrs_p x16, forced (0x55).
  // 변환 중(Converting)이면 false/Err::Busy (실패 카운트 안 함). I2C 쓰기 실패는 실패 카운트.
  bool trigger(uint32_t now_ms);
  // 비차단. true = 새 Reading. false = (a) 아직 변환 중 (converting()==true) 또는 (b) 실패 (converting()==false,
  // lastError() != None, 실패 카운터 증가) 또는 (c) trigger 안 된 상태.
  bool poll(uint32_t now_ms, Reading* out);
  bool converting() const { return converting_; }

  // 실패 정책 (엔진: 10회 / 3 s 규칙)
  uint32_t consecutiveFailures() const { return consec_; }
  uint32_t firstFailureMs() const { return first_fail_ms_; }   // 연속 실패 시작 시각 (consec>0 일 때 유효)
  // consec >= max_fail  또는  (consec>0 이고 now-first >= window_ms) 이면 true.
  bool failureBudgetExceeded(uint32_t now_ms, uint32_t max_fail = 10, uint32_t window_ms = 3000) const;
  void clearFailures() { consec_ = 0; first_fail_ms_ = 0; }
  uint32_t totalFailures() const { return total_fail_; }
  uint32_t totalOk() const { return total_ok_; }
  Err lastError() const { return last_err_; }
  Chip chip() const { return chip_; }
  uint8_t chipId() const { return chip_id_; }
  uint8_t addr() const { return addr_; }
  uint32_t i2cOps() const { return ops_; }             // 누적 트랜잭션 수 (진단/상한 시험)
  const Bmp280Calib& calib() const { return calib_; }

 private:
  I2cBus* bus_;
  uint8_t addr_;
  uint8_t chip_id_;
  Chip chip_;
  bool begun_;
  bool converting_;
  uint32_t t_trig_;
  Bmp280Calib calib_;
  uint32_t seq_, consec_, first_fail_ms_, total_fail_, total_ok_, ops_;
  Err last_err_;

  void clear();
  bool readReg(uint8_t reg, uint8_t* v);
  bool readRegs(uint8_t reg, uint8_t* v, size_t n);
  bool writeReg(uint8_t reg, uint8_t v);
  void fail(uint32_t now_ms, Err e);
};

}  // namespace pc
