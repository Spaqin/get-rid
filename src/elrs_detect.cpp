#include "board.h"  // capability macros (BOARD_HAS_ELRS_DETECT gate)
#include "elrs_detect.h"

// ELRS presence detection implementation (E32N28P + XIAO ESP32-S3).
// The whole body is capability-gated: on XIAO ESP32-C5 this TU compiles to
// nothing, keeping that board's RAM/flash footprint byte-identical (C5 is
// skipped — different radio). There is deliberately NO #else stub branch -
// a stub would link into the C5 build and change its footprint.
#if defined(BOARD_HAS_ELRS_DETECT)

bool elrsDetectInit(void) {
  Serial.println("ELRS detect: scaffolding (radio path pending)");
  return true;
}

bool elrsDetectPresent(void) {
  return false;
}

#endif  // BOARD_HAS_ELRS_DETECT