#pragma once
#include <stdbool.h>

// SD card mount layer. E32N28P: onboard microSD on 1-bit SDMMC; XIAO boards
// have no card slot, so the whole layer compiles to stubs returning false.
// Contract: never auto-format the card; mount failure degrades gracefully
// (one console line, scanning continues). See spec §4/§6.
bool sdInit(void);     // mount SDMMC 1-bit at /sd; false on no card/error
bool sdMounted(void);  // true after a successful sdInit