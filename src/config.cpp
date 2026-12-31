#include "config.h"
#include "board.h"
#include "sd_card.h"  // sdMounted(): has the card mounted?

// Needed by BOTH branches: the non-SD stub branch has no Arduino.h, so it
// must get snprintf/NULL from the C headers directly.
#include <stddef.h>  // NULL
#include <stdio.h>   // snprintf

#if defined(BOARD_HAS_SD)
  #include <Arduino.h>
  #include <SD_MMC.h>
  #include <ArduinoJson.h>
  #include <string.h>
  #include <stdio.h>
  #include <ctype.h>

  static device_config_t s_config;

  // Bounded copy (this toolchain declares no strlcpy; snprintf is the
  // equivalent).
  static void copyBounded(char *dst, size_t dstsz, const char *src) {
    if (!src) { dst[0] = '\0'; return; }
    snprintf(dst, dstsz, "%s", src);
  }

  static void configSetDefaults(void) {
    copyBounded(s_config.display_type, sizeof(s_config.display_type), "text");
    copyBounded(s_config.log_system, sizeof(s_config.log_system), "new");
    s_config.led_brightness = 70;
    s_config.volume = 80;
    s_config.lcd_backlight = 100;
    s_config.battery_divider_ratio = 2.0f;
    s_config.dronetype_count = 0;
#if defined(BOARD_HAS_ELRS_DETECT)
    s_config.elrs_scan_enable = true; // default ON (owner ruling 2026-12-29);
                                      // covers the no-SD and missing-key paths
    s_config.elrs_period_s = 0;       // 0 = built-in ELRS_CHECK_INTERVAL_MS (300 ms)
    s_config.elrs_audio_path[0] = '\0'; // absent/empty key -> beep alert fallback
#endif
  }

  // Optional string key -> bounded copy; missing/non-string leaves dst as-is.
  static void copyOptStr(char *dst, size_t dstsz, JsonVariant v) {
    if (v.is<const char *>()) copyBounded(dst, dstsz, v.as<const char *>());
  }

  // Optional percent key (int or float), clamped 0-100; else default.
  static uint8_t optPercent(JsonVariant v, uint8_t def) {
    float f;
    if (v.is<int>()) f = (float)v.as<int>();
    else if (v.is<float>()) f = v.as<float>();
    else return def;
    if (f < 0.0f) f = 0.0f;
    if (f > 100.0f) f = 100.0f;
    return (uint8_t)(f + 0.5f);
  }

  bool configLoad(void) {
    configSetDefaults();
    if (!sdMounted()) {
      Serial.println("config: using defaults");
      return false;
    }
    File f = SD_MMC.open("/config.json", FILE_READ);
    if (!f) {
      Serial.println("config: using defaults");
      return false;
    }
    // ArduinoJson 6's base JsonDocument has a protected ctor/dtor -
    // DynamicJsonDocument (heap) is the valid form. 8 KiB pool covers 16 full
    // dronetype entries with headroom; an oversized file fails soft
    // (NoMemory -> defaults + warning).
    DynamicJsonDocument doc(8192);
    DeserializationError err = deserializeJson(doc, f);
    f.close();
    if (err) {
      // Malformed file: defaults + one warning line, never a crash/reset.
      Serial.printf("config: bad JSON (%s) - using defaults\n", err.c_str());
      return false;
    }

    copyOptStr(s_config.display_type, sizeof(s_config.display_type), doc["displaytype"]);
    s_config.led_brightness = optPercent(doc["led_brightness"], s_config.led_brightness);
    s_config.volume = optPercent(doc["volume"], s_config.volume);
    s_config.lcd_backlight = optPercent(doc["lcd_backlight"], s_config.lcd_backlight);

    // log_system: "new"/"append" case-insensitive; anything else -> "new".
    if (doc["log_system"].is<const char *>()) {
      char ls[8];
      copyBounded(ls, sizeof(ls), doc["log_system"].as<const char *>());
      for (char *p = ls; *p; p++) *p = (char)tolower((unsigned char)*p);
      if (strcmp(ls, "append") == 0) copyBounded(s_config.log_system, sizeof(s_config.log_system), "append");
      // "new" (and everything else) keeps the default "new".
    }

    if (doc["battery_divider_ratio"].is<int>() || doc["battery_divider_ratio"].is<float>()) {
      float r = doc["battery_divider_ratio"].is<int>()
                    ? (float)doc["battery_divider_ratio"].as<int>()
                    : doc["battery_divider_ratio"].as<float>();
      if (r < 1.0f) r = 1.0f;
      if (r > 5.0f) r = 5.0f;
      s_config.battery_divider_ratio = r;
    }

#if defined(BOARD_HAS_ELRS_DETECT)
    // Optional bool key; absent/malformed -> default (true).
    if (doc["elrs_scan_enable"].is<bool>()) {
      s_config.elrs_scan_enable = doc["elrs_scan_enable"].as<bool>();
    }
    // Optional int key; absent/malformed -> default (0 = built-in 300 ms).
    // Clamped to [0, 3600] seconds.
    if (doc["elrs_period_s"].is<int>()) {
      long p = doc["elrs_period_s"].as<long>();
      if (p < 0) p = 0;
      if (p > 3600) p = 3600;
      s_config.elrs_period_s = (uint16_t)p;
    }
    // Optional string key; missing/non-string leaves dst as-is (empty -> beep).
    copyOptStr(s_config.elrs_audio_path, sizeof(s_config.elrs_audio_path), doc["elrs_audio_path"]);
#endif

    if (doc["dronetype"].is<JsonArray>()) {
      JsonArray arr = doc["dronetype"].as<JsonArray>();
      for (JsonVariant e : arr) {
        if (s_config.dronetype_count >= CONFIG_MAX_DRONE_TYPES) break;
        if (!e.is<JsonObject>()) continue; // non-object entry: skip, never crash
        dronetype_t *d = &s_config.dronetype[s_config.dronetype_count++];
        memset(d, 0, sizeof(*d)); // missing fields -> empty strings
        copyOptStr(d->oui, sizeof(d->oui), e["oui"]);
        copyOptStr(d->manufacturer, sizeof(d->manufacturer), e["manufacturer"]);
        copyOptStr(d->model, sizeof(d->model), e["model"]);
        copyOptStr(d->led_color, sizeof(d->led_color), e["led_color"]);
        copyOptStr(d->audio_path, sizeof(d->audio_path), e["audio_path"]);
        copyOptStr(d->graphic, sizeof(d->graphic), e["graphic"]);
      }
    }
    // Unknown keys are ignored (ArduinoJson default).

    Serial.printf("config: display=%s led=%u%% lcd=%u%% vol=%u log=%s types=%u\n",
                  s_config.display_type, s_config.led_brightness,
                  s_config.lcd_backlight, s_config.volume,
                  s_config.log_system, s_config.dronetype_count);
    return true;
  }

  const device_config_t *configGet(void) { return &s_config; }

  const dronetype_t *configFindDronetype(const uint8_t mac[6]) {
    if (!mac) return NULL;
    // Pass 1: exact 3-byte OUI match (separators/case insensitive).
    char want[7];
    for (int i = 0; i < 3; i++) snprintf(&want[i * 2], 3, "%02X", mac[i]);
    for (uint8_t i = 0; i < s_config.dronetype_count; i++) {
      const dronetype_t *d = &s_config.dronetype[i];
      if (d->oui[0] == '\0' || d->oui[0] == '*') continue; // skipped here
      char norm[7];
      int n = 0;
      for (const char *p = d->oui; *p && n < 6; p++) {
        if (*p == ':' || *p == '-' || *p == ' ') continue;
        norm[n++] = (char)toupper((unsigned char)*p);
      }
      if (n == 6 && strncmp(norm, want, 6) == 0) return d;
    }
    // Pass 2: wildcard fallback ("oui": "*").
    for (uint8_t i = 0; i < s_config.dronetype_count; i++) {
      if (s_config.dronetype[i].oui[0] == '*') return &s_config.dronetype[i];
    }
    return NULL;
  }

#else // no SD slot on this board: defaults only, no SD/JSON dependencies
  static device_config_t s_stub;
  static bool s_stubReady = false;

  bool configLoad(void) { return false; }

  const device_config_t *configGet(void) {
    if (!s_stubReady) {
      snprintf(s_stub.display_type, sizeof(s_stub.display_type), "%s", "text");
      snprintf(s_stub.log_system, sizeof(s_stub.log_system), "%s", "new");
      s_stub.led_brightness = 70;
      s_stub.volume = 80;
      s_stub.lcd_backlight = 100;
      s_stub.battery_divider_ratio = 2.0f;
      s_stub.dronetype_count = 0;
#if defined(BOARD_HAS_ELRS_DETECT)
      s_stub.elrs_scan_enable = true; // default ON on no-SD boards (XIAO S3):
                                      // no config file exists, so the field is
                                      // always the default (owner ruling).
      s_stub.elrs_period_s = 0;       // 0 = built-in ELRS_CHECK_INTERVAL_MS (300 ms)
      s_stub.elrs_audio_path[0] = '\0'; // no SD -> beep alert fallback always
#endif
      s_stubReady = true;
    }
    return &s_stub;
  }

  const dronetype_t *configFindDronetype(const uint8_t mac[6]) {
    (void)mac;
    return NULL;
  }
#endif