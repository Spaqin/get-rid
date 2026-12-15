#pragma once
#include <stdbool.h>

// SD card mount + log layer. E32N28P: onboard microSD on 1-bit SDMMC; XIAO
// boards have no card slot, so the whole layer compiles to stubs returning
// false. Contract: never auto-format the card; mount failure degrades
// gracefully (one console line, scanning continues); logging is additive to
// UART (SD + UART when a card is present, UART only otherwise; UART JSON
// output stays byte-identical). See spec §4/§6.
bool sdInit(void);     // mount SDMMC 1-bit at /sd; false on no card/error
bool sdMounted(void);  // true after a successful sdInit

// F2: detection-JSON logging to Log-N files (no extension) at card root.
bool sdLogInit(void);              // pick target Log-N (new/append per config log_system), open append, write boot marker; false if unavailable
bool sdLogLine(const char *json);  // append one line + "\n", flush; false if logging disabled/failed