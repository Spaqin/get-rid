#pragma once
#include <stdint.h>
#include <stdbool.h>

// Battery monitor layer. Capability-gated on BOARD_HAS_BATTERY_ADC: the
// E32N28P battery voltage divider feeds IO9 (ADC1_CH8); the XIAO boards have
// no battery sense, so this layer compiles to stubs there (call sites gated
// too - footprint identical).
//
// No USB detection: the board has no USB-detect/charge-status pin (ruling
// 9.1) - every reading reflects the ADC only.

bool     batteryInit(void);     // ADC pin + 11 dB attenuation; false on failure
uint16_t batteryReadMv(void);   // averaged battery voltage in mV (8-sample avg x divider ratio)
uint8_t  batteryPercent(void);  // 0-100, linear 3300 mV -> 0 %, 4200 mV -> 100 %, clamped

// One-line serial debug dump: raw ADC counts, calibrated pin mV, pack mV,
// configured divider ratio and percent - all from one consistent sample set.
// Called from the 60 s battery refresh in loop() (and once at boot) as a
// debugging/calibration aid; safe no-op stub on boards without the ADC.
void     batteryDebugDump(void);