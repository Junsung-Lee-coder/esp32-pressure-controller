// pc_i2c.h -- 추상 I2C 버스 (펌웨어: Wire/IDF 어댑터, 호스트 시험: 가짜 레지스터 맵).
// Arduino 헤더 의존 없음. 모든 호출은 짧은 트랜잭션이며 실패(NACK/타임아웃/버스 오류)는 false.
// 구현은 자체 타임아웃을 가져야 하며(권장 <= 10 ms/트랜잭션) 무한 대기 금지.
// 스레드 안전성: 한 버스에 여러 태스크가 접근하면 어댑터가 뮤텍스로 직렬화한다.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace pc {

class I2cBus {
 public:
  virtual ~I2cBus() {}
  // addr(7비트) 로 n 바이트 전송. stop=false 면 STOP 없이 반복 시작(repeated start)을 위해 버스를 유지.
  virtual bool write(uint8_t addr, const uint8_t* data, size_t n, bool stop) = 0;
  // addr 로부터 n 바이트 수신 (마지막 바이트 NACK + STOP).
  virtual bool read(uint8_t addr, uint8_t* data, size_t n) = 0;
  // 쓰기(레지스터 포인터) -> repeated start -> 읽기. 한 트랜잭션.
  virtual bool writeRead(uint8_t addr, const uint8_t* w, size_t wn, uint8_t* r, size_t rn) = 0;
};

}  // namespace pc
