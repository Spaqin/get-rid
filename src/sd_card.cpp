#include "sd_card.h"
#include "board.h"

#if defined(BOARD_HAS_SD)
  #include <Arduino.h>
  #include <SD_MMC.h>

  static bool s_mounted = false;

  bool sdInit(void) {
    if (s_mounted) return true;
    // 3-arg setPins overload = 1-bit mode (CLK/CMD/D0 only).
    SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
    // mountpoint /sd, mode1bit = true, format_if_mount_failed = false (never
    // auto-format — standing ruling).
    if (SD_MMC.begin("/sd", true, false)) {
      s_mounted = true;
      Serial.println("SD mounted (/sd)");
      return true;
    }
    Serial.println("SD mount failed (no card or not FAT32)");
    return false;
  }

  bool sdMounted(void) { return s_mounted; }

#else // boards without a card slot: empty TU, stubs only
  bool sdInit(void) { return false; }
  bool sdMounted(void) { return false; }
#endif