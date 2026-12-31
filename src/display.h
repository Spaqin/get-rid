#pragma once

// LCD display layer (text renderer, GUI renderer). Capability-gated
// on BOARD_HAS_LCD: the E32N28P has an onboard 320x240 ILI9341 SPI TFT; the
// XIAO boards have no panel and this layer compiles to no-ops there (call
// sites gated too - footprint identical).
//
// displayShowState() branches on configGet()->display_type - exact
// "gui" selects the GUI renderer (SD BMP logo per dronetype.graphic +
// generic quadcopter fallback), anything else ("text", unknown, absent)
// keeps the text renderer. Signatures unchanged.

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

// Battery widget refresh (F7, E32N28P only): redraws ONLY the top-right
// battery bar - no full-screen redraw, no flicker. Called every 60 s from
// loop(); also drawn as part of displayShowState(). No-op when the panel
// init failed or the board has no battery ADC. Call sites in main.cpp are
// capability-gated; the XIAO stub is never referenced (footprint identical).
void displayShowBattery(void);

// ELRS presence indicator (F3, E32N28P only): redraws ONLY the lower-right
// indicator corner - no full-screen redraw, no flicker. Draws "FPV (ELRS)!"
// while an ELRS link is latched present; clears the corner when not. Called
// on every presence change from loop(); also drawn as part of
// displayShowState(). No-op when the panel init failed or the board has no
// panel. Call sites in main.cpp are capability-gated; the XIAO stub is never
// referenced (footprint identical).
void displayShowElrs(bool present);