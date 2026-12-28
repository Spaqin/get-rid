#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "board.h"

// ES8311 codec control (I2C, playback-only) - E32N28P only.
// The codec sits on the E32N28P I2S audio path (BUZZER_DRIVER_I2S); no other
// platform in this repo has one. Importers gate on the driver selector
// (audio.cpp includes this only inside its BUZZER_DRIVER_I2S branch); the
// stubs below keep the module a compile-to-nothing empty TU elsewhere
// (capability-gating rule).
//
// API: primitives, not patterns. MCLK = 256 x fs at every sample rate, so the
// codec needs no per-rate reconfiguration.

#if BUZZER_DRIVER == BUZZER_DRIVER_I2S

// I2C bus init (I2C_SDA_PIN / I2C_SCL_PIN) + chip-ID probe + the playback-only
// power-up sequence. Returns true only when the codec answered and the whole
// sequence completed. Any failure warns once internally and degrades
// gracefully: the caller keeps running and only the analog path
// is dead. Never crashes, never retries.
bool es8311_init(void);

// Mute/unmute the DAC output (0X31 DSM/DEM bits). Recommended in audioOff()
// before the amp is disabled (speaker pop). No-op when the codec is absent.
void es8311_mute(bool on);

// Write 0X32 DAC_VOLUME (0.5 dB/step, 0XBF = 0 dB). User volume is codec-side:
// audioInit() maps config "volume" (0-100) through this
// helper once after init. No-op when the codec is absent.
void es8311_set_dac_volume(uint8_t v);

#else  // no codec on this platform: the module compiles to nothing

inline bool es8311_init(void) { return false; }
inline void es8311_mute(bool on) { (void)on; }
inline void es8311_set_dac_volume(uint8_t v) { (void)v; }

#endif