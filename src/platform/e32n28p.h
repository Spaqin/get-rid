#pragma once
#ifdef PLATFORM_E32N28P

// E32N28P: ESP32-S3 dual-core LX7 @ 240 MHz, 512 KB SRAM, 8 MB OPI PSRAM,
// 16 MB flash, WiFi 2.4 GHz b/g/n, BT 5.0 + BLE. See E32N28P.txt.
#define BOARD_NAME           "E32N28P (ESP32-S3)"

// Buzzer: IO3. NOTE: no passive buzzer is wired to IO3 on this board, so
// tone() is silent by design. Per-UAV sounds arrive later via the I2S audio
// amplifier (IO1 enable, IO4 MCLK, IO5 BCLK, IO6 DIN, IO7 LRCK, IO8 DOUT).
#define BUZZER_PIN           3

// Onboard microSD card (SDIO/SDMMC, 1-bit wiring). D1..D3 = IO41/48/47:
// 4-bit mode is a fallback only; F1 mounts 1-bit (spec §4).
#define BOARD_HAS_SD    1
#define SD_CLK_PIN      38
#define SD_CMD_PIN      40
#define SD_D0_PIN       39   /* D1..D3 = 41/48/47: 4-bit fallback only */

// Onboard addressable RGB LED: IO42, single WS2812-family LED, GRB order.
#define LED_DRIVER           LED_DRIVER_NEOPIXEL
#define LED_PIN              42
#define LED_COUNT            1
#define LED_COLOR_ORDER      GRB

#define DUAL_BAND_ENABLED    0  // 2.4 GHz only (WiFi promisc on ch 6)
#define TASK_PINNING_ENABLED 1  // dual-core LX7

#endif // PLATFORM_E32N28P