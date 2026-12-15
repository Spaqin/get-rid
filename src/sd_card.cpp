#include "sd_card.h"
#include "board.h"

#if defined(BOARD_HAS_SD)
  #include <Arduino.h>
  #include <SD_MMC.h>
  #include "config.h"  // configGet(): log_system for the log-target choice
  #include <string.h>  // strncmp/strlen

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

  // --- F2: detection-JSON logging (additive to UART; spec §6) ---
  static File s_log_file;
  static bool s_log_enabled = false;

  bool sdLogInit(void) {
    if (!s_mounted) return false;
    // Scan the card root for existing Log-* files. Strict match: "Log-"
    // followed by digits only (an entry like "Log-notes.txt" never counts;
    // only Log-<integer> participates in numbering).
    int maxN = 0;
    File root = SD_MMC.open("/");
    if (!root) {
      Serial.println("SD log: cannot open card root - logging disabled");
      return false;
    }
    File entry = root.openNextFile();
    while (entry) {
      const char *name = entry.name();
      if (strncmp(name, "Log-", 4) == 0) {
        const char *p = name + 4;
        bool digits = (*p != '\0');
        long v = 0;
        for (; *p; p++) {
          if (*p < '0' || *p > '9') { digits = false; break; }
          if (v < 100000000L) v = v * 10 + (*p - '0');  // saturate absurd names
        }
        if (digits && (int)v > maxN) maxN = (int)v;
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();

    // Target per config log_system (ruling 9.5): "new" -> Log-(max+1);
    // "append" -> latest existing Log-N, or Log-1 when none exists.
    const char *ls = configGet()->log_system;
    int target = (strcmp(ls, "append") == 0) ? ((maxN >= 1) ? maxN : 1)
                                             : (maxN + 1);
    char path[16];
    snprintf(path, sizeof(path), "/Log-%d", target);

    s_log_file = SD_MMC.open(path, FILE_APPEND);
    if (!s_log_file) {
      Serial.println("SD log: cannot open log file - logging disabled");
      s_log_enabled = false;
      return false;
    }
    // Boot marker line (plan Task 1); failure here disables logging too.
    static const char marker[] = "{\"status\":\"boot\",\"board\":\"E32N28P\"}";
    if (s_log_file.print(marker) != sizeof(marker) - 1 ||
        s_log_file.print('\n') != 1) {
      Serial.println("SD log: boot marker write failed - logging disabled");
      s_log_file.close();
      s_log_enabled = false;
      return false;
    }
    s_log_file.flush();
    s_log_enabled = true;
    Serial.printf("SD log: writing to %s (%s)\n", path, ls);
    return true;
  }

  bool sdLogLine(const char *json) {
    if (!s_log_enabled || !s_log_file) return false;
    // One line per detection: the exact UART JSON + "\n", flushed.
    size_t n = strlen(json);
    bool ok = (s_log_file.print(json) == n) && (s_log_file.print('\n') == 1);
    s_log_file.flush();
    if (!ok || !s_log_file) {
      // One warning, then disabled for the rest of the session (review
      // focus 1/2); scanning never sees a retry storm.
      Serial.println("SD log write failed - disabling");
      s_log_enabled = false;
      s_log_file.close();
      return false;
    }
    return true;
  }

#else // boards without a card slot: empty TU, stubs only
  bool sdInit(void) { return false; }
  bool sdMounted(void) { return false; }
  bool sdLogInit(void) { return false; }
  bool sdLogLine(const char *json) { (void)json; return false; }
#endif