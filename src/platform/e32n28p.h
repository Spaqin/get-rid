#pragma once
#ifdef PLATFORM_E32N28P

// E32N28P: ESP32-S3 dual-core LX7 @ 240 MHz, 512 KB SRAM, 8 MB OPI PSRAM,
// 16 MB flash, WiFi 2.4 GHz b/g/n, BT 5.0 + BLE. See E32N28P.txt.
#define BOARD_NAME           "E32N28P (ESP32-S3)"

// Buzzer: IO3 (legacy tone() pin; no passive buzzer is wired to it on this
// board, so tone() stays silent by design). F5 delivers beeps via the I2S
// amp + speaker defined below instead.
#define BUZZER_PIN           3
#define BUZZER_DRIVER        BUZZER_DRIVER_I2S

// I2S audio: onboard amp + speaker (spec section 4 / E32N28P.txt).
// PA enable is active LOW (LOW = amp enabled). DIN (IO6, mic) is unused by
// the beep path (spec section 10 non-goals: no I2S input); kept for parity.
#define BOARD_HAS_I2S_AUDIO 1
#define I2S_PA_PIN    1   /* active LOW */
#define I2S_MCLK_PIN  4
#define I2S_BCLK_PIN  5
#define I2S_DOUT_PIN  8   /* was 6: DACDAT=IO8 per reference wiring */
#define I2S_LRCK_PIN  7
#define I2S_DIN_PIN   6   /* unused (RX path); was 8 */

// ES8311 codec control bus (E32N28P.txt: IIC SDA = IO16, SCL = IO15).
#define I2C_SDA_PIN   16
#define I2C_SCL_PIN   15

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

// LCD: 320x240 ILI9341 SPI TFT (panel confirmed 2026-12-13). Backlight on
// IO45, active-high. No RST GPIO - the panel's RST line is shared with EN,
// so the ILI9341 is software-reset by the driver (rst = -1).
#define BOARD_HAS_LCD    1
#define LCD_CS_PIN       10
#define LCD_DC_PIN       46
#define LCD_SCLK_PIN     12
#define LCD_MOSI_PIN     11
#define LCD_MISO_PIN     13
#define LCD_BL_PIN       45

#define DUAL_BAND_ENABLED    0  // 2.4 GHz only (WiFi promisc on ch 6)
#define TASK_PINNING_ENABLED 1  // dual-core LX7

#endif // PLATFORM_E32N28P