#pragma once

// LCD text display layer (F3). Capability-gated on BOARD_HAS_LCD: the E32N28P
// has an onboard 320x240 ILI9341 SPI TFT; the XIAO boards have no panel and
// this layer compiles to no-ops there (call sites gated too - footprint
// identical). F4 will branch on configGet()->display_type inside
// displayShowState(); F3 always renders text.

#include <stdbool.h>

#include "id_data.h"  // struct id_data (shared decoded-drone record)

typedef enum {
  DISPLAY_NO_DRONE,   // Scanning... screen
  DISPLAY_DRONE,      // Drone data screen (uav non-NULL)
  DISPLAY_HEARTBEAT   // Drone in range + link OK screen
} display_state_t;

// Bring up the panel: backlight on, SPI up, ILI9341 init (software reset -
// no RST GPIO on this board), splash. Returns false on failure (e.g. SPI bus
// start failed); the caller then simply never calls displayShowState -
// scanning continues regardless.
bool displayInit(void);

// Single render entry point. state selects the screen; uav supplies drone
// data for DISPLAY_DRONE and may be NULL for NO_DRONE / HEARTBEAT (the layer
// keeps its own last-seen copy for those). Direct draws only - no
// framebuffer (SRAM is tight with WiFi+BLE). Task context only, not ISR-safe.
void displayShowState(display_state_t state, const id_data *uav);