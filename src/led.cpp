#include "led.h"
#include "board.h"

const uint8_t LED_COLOR_DETECT[3]    = {255,   0,   0}; // red
const uint8_t LED_COLOR_HEARTBEAT[3] = {  0,   0,  80}; // dim blue
const uint8_t LED_COLOR_BOOT[3]      = {255, 255, 255}; // white

#if LED_DRIVER != LED_DRIVER_GPIO && LED_DRIVER != LED_DRIVER_NEOPIXEL
  #error "LED_DRIVER not set by the platform header (expected LED_DRIVER_GPIO or LED_DRIVER_NEOPIXEL)"
#elif LED_DRIVER == LED_DRIVER_GPIO
  // ---- GPIO backend (XIAO boards): identical to the old digitalWrite path.
  #include <Arduino.h>

  static void gpioWrite(bool on) {
    const int active = LED_INVERTED ? LOW : HIGH;
    digitalWrite(LED_PIN, on ? active : !active);
  }

  void ledInit() {
    pinMode(LED_PIN, OUTPUT);
    gpioWrite(false);
    Serial.printf("LED initialized on GPIO%d (inverted: %s)\n",
                  LED_PIN, LED_INVERTED ? "yes" : "no");
  }

  void ledSetBrightness(uint8_t percent) { (void)percent; } // GPIO LED has no brightness control

  void ledSetRgb(uint8_t r, uint8_t g, uint8_t b) {
    gpioWrite((r | g | b) != 0); // any non-black color = LED on
  }

  void ledShow(const uint8_t rgb[3]) { ledSetRgb(rgb[0], rgb[1], rgb[2]); }

  void ledOff() { gpioWrite(false); }

#else // LED_DRIVER == LED_DRIVER_NEOPIXEL
  // ---- Addressable RGB backend (E32N28P and friends). FastLED is included
  // ONLY here; hardware RMT on ESP32-S3 (no CPU bit-banging).
  #include <Arduino.h>
  #include <FastLED.h>

  static CRGB s_strip[LED_COUNT];

  void ledInit() {
    FastLED.addLeds<WS2812B, LED_PIN, LED_COLOR_ORDER>(s_strip, LED_COUNT);
    FastLED.setBrightness(180); // ~70% cap: single indicator, avoid searing
    ledOff();
    Serial.printf("RGB LED initialized on GPIO%d (%d x %s)\n",
                  LED_PIN, LED_COUNT, "GRB");
  }

  void ledSetBrightness(uint8_t percent) {
    // No show() here: brightness applies to the next show. 180 (~70%) is the
    // ledInit default; config overrides it at boot (F1).
    FastLED.setBrightness((uint8_t)map(constrain((int)percent, 0, 100), 0, 100, 0, 255));
  }

  void ledSetRgb(uint8_t r, uint8_t g, uint8_t b) {
    s_strip[0] = CRGB(r, g, b);
    FastLED.show();
  }

  void ledShow(const uint8_t rgb[3]) { ledSetRgb(rgb[0], rgb[1], rgb[2]); }

  void ledOff() {
    s_strip[0] = CRGB::Black;
    FastLED.show();
  }
#endif