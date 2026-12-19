#pragma once

// LED driver selectors (platform headers pick one via LED_DRIVER).
#define LED_DRIVER_GPIO     1  // plain GPIO LED (LED_PIN + LED_INVERTED)
#define LED_DRIVER_NEOPIXEL 2  // addressable WS2812-family strip (LED_PIN data, LED_COUNT, LED_COLOR_ORDER)

// Buzzer/audio driver selectors (platform headers pick one via BUZZER_DRIVER).
#define BUZZER_DRIVER_TONE 1  // simple piezo buzzer: tone(BUZZER_PIN, ...) (XIAO)
#define BUZZER_DRIVER_I2S  2  // I2S amp + speaker square wave (E32N28P); see audio.h

#include "platform/xiao_esp32s3.h"
#include "platform/xiao_esp32c5.h"
#include "platform/e32n28p.h"
#if !defined(PLATFORM_XIAO_ESP32S3) && !defined(PLATFORM_XIAO_ESP32C5) && !defined(PLATFORM_E32N28P)
  #error "No platform selected. Add -DPLATFORM_XIAO_ESP32S3, -DPLATFORM_XIAO_ESP32C5 or -DPLATFORM_E32N28P to build_flags in platformio.ini."
#endif