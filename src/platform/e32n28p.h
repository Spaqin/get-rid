#pragma once
#ifdef PLATFORM_E32N28P

// E32N28P: ESP32-S3 dual-core LX7 @ 240 MHz, 512 KB SRAM, 8 MB OPI PSRAM,
// 16 MB flash, WiFi 2.4 GHz b/g/n, BT 5.0 + BLE. See E32N28P.txt.
#define BOARD_NAME           "E32N28P (ESP32-S3)"

// Buzzer: IO3. NOTE: no passive buzzer is wired to IO3 on this board, so
// tone() is silent by design. Per-UAV sounds arrive later via the I2S audio
// amplifier (IO1 enable, IO4 MCLK, IO5 BCLK, IO6 DIN, IO7 LRCK, IO8 DOUT).
#define BUZZER_PIN           3

// Onboard addressable RGB LED: IO42, single WS2812-family LED, GRB order.
#define LED_DRIVER           LED_DRIVER_NEOPIXEL
#define LED_PIN              42
#define LED_COUNT            1
#define LED_COLOR_ORDER      GRB
// Ignored by the NeoPixel backend (led.cpp never reads it here). Defined only
// so the not-yet-migrated main.cpp initializeLED() still compiles; removed in
// the commit that routes main.cpp through the LED layer.
#define LED_INVERTED         0

#define DUAL_BAND_ENABLED    0  // 2.4 GHz only (WiFi promisc on ch 6)
#define TASK_PINNING_ENABLED 1  // dual-core LX7

#endif // PLATFORM_E32N28P