#ifdef PLATFORM_XIAO_ESP32S3
  #define BOARD_NAME           "XIAO ESP32-S3 (2.4GHz)"
  #define BUZZER_PIN           3    // GPIO3 (physical D2), PWM-capable
  #define BUZZER_DRIVER        BUZZER_DRIVER_TONE
  #define LED_DRIVER           LED_DRIVER_GPIO
  #define LED_PIN              21   // GPIO21, onboard orange LED
  #define LED_INVERTED         1    // 1 = active-low
  #define DUAL_BAND_ENABLED    0    // no 5 GHz radio
  #define TASK_PINNING_ENABLED 1    // dual-core: pin tasks to cores

  // Raw-PHY ELRS sync-channel presence detector. XIAO ESP32-S3 has the same
  // ESP32-S3 radio as E32N28P, so the detector ports cleanly. The XIAO S3 has
  // no SD card, so the config toggle stays at its default (ELRS always on).
  // (xiao_esp32c5.h deliberately does NOT define this — C5 is skipped.)
  #define BOARD_HAS_ELRS_DETECT 1
#endif