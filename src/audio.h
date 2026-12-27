#pragma once
#include <stdint.h>
#include <stdbool.h>

// Audio layer (spec §6): primitives, not patterns. Callers own timing -
// buzzerTask keeps its vTaskDelay rhythm exactly as pre-F5.
// XIAO boards (BUZZER_DRIVER_TONE): plain tone(BUZZER_PIN, ...) - unchanged.
// E32N28P (BUZZER_DRIVER_I2S): I2S amp + speaker square wave at full scale;
// output level is the ES8311 DAC volume (config "volume"). F6 adds WAV
// playback on top of this layer.

// Bring up the audio path (I2S: PA enable + TX 44.1 kHz 16-bit mono).
// Returns false on failure, or when volume is 0 (audio path disabled) -
// beeps/WAV then become silent no-ops and the device keeps scanning.
// Always true on the tone() boards (no-op).
bool audioInit(void);

// One square-wave beep: freq_hz for duration_ms, at full scale (output level
// is the codec DAC volume, not a per-call parameter).
// Blocks for the duration (buzzerTask context; mirrors tone() usage there).
void audioBeep(uint16_t freq_hz, uint32_t duration_ms);

// Silence + power down (I2S: flush zeros, then PA high = amp disabled).
// No-op on the tone() boards (passive piezo self-stops after tone()).
void audioOff(void);

// Play a PCM 16-bit mono WAV from the SD card at the file's own sample rate
// (E32N28P / I2S boards only - not defined on tone() boards, which never
// call it). Returns false on a missing or unplayable file so the caller can
// fall back to beeps. Blocks for the duration of the clip (buzzerTask or
// setup context only - never BLE/WiFi callbacks).
bool audioPlayWav(const char *sd_path);