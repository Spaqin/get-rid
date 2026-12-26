#pragma once
#include <stdint.h>
#include <stdbool.h>

// Device configuration parsed from /config.json on the SD card (spec §5).
// Every key is optional; absent/unreadable/malformed file -> built-in
// defaults, device fully functional (standing ruling). ArduinoJson 6.
#define CONFIG_MAX_DRONE_TYPES 16

typedef struct {
  char oui[20];          // MAC prefix, separators optional; "*" = wildcard
  char manufacturer[32];
  char model[32];
  char led_color[8];     // "#RRGGBB"
  char audio_path[64];   // SD path, F6
  char graphic[64];      // SD path (BMP), F4
} dronetype_t;

typedef struct {
  char display_type[8];      // "text" | "gui"
  char log_system[8];        // "new" | "append"
  uint8_t led_brightness;    // 0-100
  uint8_t volume;            // 0-100 master volume (I2S: codec DAC; tone(): unused)
  uint8_t lcd_backlight;     // 0-100 (E32N28P LCD backlight PWM duty; F3)
  float battery_divider_ratio; // 1.0-5.0
  uint8_t dronetype_count;
  dronetype_t dronetype[CONFIG_MAX_DRONE_TYPES];
} device_config_t;

bool configLoad(void);   /* true if loaded from SD; false -> defaults active */
const device_config_t *configGet(void);
/* Match by MAC OUI: exact 3-byte match wins; "oui":"*" wildcard is fallback;
   entries without oui are skipped. NULL when nothing matches. (F4/F6.) */
const dronetype_t *configFindDronetype(const uint8_t mac[6]);