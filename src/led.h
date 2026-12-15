#pragma once
#include <stdint.h>

// RGB LED hardware abstraction. Patterns/timing live in the caller
// (buzzerTask); this layer only shows colors. The semantic palette below is
// the single seam for event->color: a future per-UAV policy (identity/type
// matching, optionally SD-configured) replaces it without touching call
// sites. See docs/superpowers/specs/2026-12-13-rgb-led-e32n28p-design.md.
void ledInit();
void ledSetBrightness(uint8_t percent); // 0-100; applies to next show (no show here)
void ledSetRgb(uint8_t r, uint8_t g, uint8_t b);
void ledShow(const uint8_t rgb[3]);
void ledOff();

extern const uint8_t LED_COLOR_DETECT[3];    // detection alert: red
extern const uint8_t LED_COLOR_HEARTBEAT[3]; // heartbeat: dim blue
extern const uint8_t LED_COLOR_BOOT[3];      // boot confirm: white