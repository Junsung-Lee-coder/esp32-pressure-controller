#pragma once
// ESP32-2432S028 modified by the owner: TFT backlight physically separated from GPIO21.
// Never instantiate Light_PWM / TFT_BL / digitalWrite(21) for backlight. Servo owns GPIO21 only.
#include <stdint.h>
#if !defined(PC_BACKLIGHT_SEPARATED) || PC_BACKLIGHT_SEPARATED != 1
#error "Owner-modified backlight separation must be explicitly confirmed for servo GPIO21"
#endif
#if defined(TFT_BL)
#error "TFT_BL is forbidden: GPIO21 belongs exclusively to the servo"
#endif
namespace board {
static const int servo=21, current=35, sda=27, scl=22, stop=0;
static const int tft_sck=14,tft_mosi=13,tft_miso=12,tft_cs=15,tft_dc=2;
static const int sd_sck=18,sd_mosi=23,sd_miso=19,sd_cs=5;
static const int tp_sck=25,tp_mosi=32,tp_miso=39,tp_cs=33,tp_irq=36;
static const int width=320,height=240;
#if defined(PANEL_ILI9341)
static const char* panel="ILI9341";
#elif defined(PANEL_ST7789)
static const char* panel="ST7789";
#else
#error "Select exactly one panel"
#endif
static_assert(servo!=current && servo!=sda && servo!=scl,"actuator pin conflict");
}
