#pragma once
// sd_volume_native.h -- private bench RFTEST: the one SD volume of the board and its bus (sd_bus.h).
// mount()/unmount() are the v0.1.50 logger's qualified sdMount/sdUnmount bodies, moved here unchanged so that BOTH owners use
// the same SPIClass(VSPI) instance, pins (SCK 18 / MISO 19 / MOSI 23 / CS 5), 10 MHz, mount point "/sd", max_files 2 and
// format_if_empty=false (a card is never formatted). Exclusive ownership keeps max_files 2 sufficient: the logger holds one
// file; every cache operation opens at most one file and closes it before returning.
#include <SPI.h>
#include <SD.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "sd_bus.h"

namespace sdbus {

class NativeVolume : public Volume {
 public:
  bool mount() override {
    static SPIClass spi(VSPI);
    spi.begin(18, 19, 23, 5);   // board::sd_sck, sd_miso, sd_mosi, sd_cs
    if (!SD.begin(5, spi, 10000000, "/sd", 2, false)) return false;
    if (SD.cardType() == CARD_NONE) { SD.end(); return false; }
    return true;
  }
  void unmount() override { SD.end(); }
};

class NativeLock : public Lock {   // static storage, no heap; never deleted. bus() is first called from setup(), before any task.
 public:
  NativeLock() { m_ = xSemaphoreCreateMutexStatic(&buf_); configASSERT(m_); }
  void lock() override { xSemaphoreTake(m_, portMAX_DELAY); }
  void unlock() override { xSemaphoreGive(m_); }
 private:
  StaticSemaphore_t buf_;
  SemaphoreHandle_t m_;
};

inline Bus& bus() {
  static NativeVolume v;
  static NativeLock l;
  static Bus b(v, l);
  return b;
}

}  // namespace sdbus
