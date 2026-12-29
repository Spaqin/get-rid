// Battery monitor: IO9 ADC (11 dB attenuation, 8-sample average) through the
// board's voltage divider. The divider ratio is the config key
// battery_divider_ratio (float, default 2.0, clamped 1.0-5.0 in configLoad),
// so the reading can be calibrated against a multimeter without rebuilding
// (ruling 9.4). Linear map 3300 mV -> 0 %, 4200 mV -> 100 %, clamped.
//
// No USB detection - the board has no such pin (ruling 9.1); the bar reflects
// the ADC only.
//
// IO9 is ADC1_CH8: ADC1 is not shared with WiFi, so readings are valid while
// scanning. analogReadMilliVolts() applies the eFuse calibration curve. No
// per-read allocation, no new task: the 60 s poll in loop() is the only
// consumer.

#include "battery.h"
// board.h MUST be included before the BOARD_HAS_BATTERY_ADC gate below: it is
// the file (via platform/<board>.h) that defines the macro. Including it
// inside the gated branch leaves the macro undefined at the #if and silently
// compiles the stub on every board (same note as display.cpp).
#include "board.h"

#if defined(BOARD_HAS_BATTERY_ADC)

#include <Arduino.h>
#include "config.h"  // configGet()->battery_divider_ratio

#define BAT_MV_EMPTY 3300  // pack voltage at 0 %
#define BAT_MV_FULL  4200  // pack voltage at 100 %
#define BAT_ADC_SAMPLES 8  // average to cut ADC noise

static bool s_batteryOk = false;

bool batteryInit(void) {
  // 11 dB attenuation -> ~0-3.1 V input range at the pin; the divider keeps
  // Vadc <= ~2.1 V for a 4.2 V pack at the default 2:1 ratio. Set it
  // globally, BEFORE the first read: the per-pin analogSetPinAttenuation()
  // is a no-op on a pin that has never been read - the core's
  // __analogChannelConfig() only reconfigures pins already on the ADC bus
  // and drops the setting otherwise (logging "Pin is not configured as
  // analog channel"). The global setter is the path that actually reaches
  // the channel config, and the calibration handle is created from the same
  // global on first read, so channel and calibration stay consistent. The
  // core default is already ADC_11db, so this is behavior-neutral today,
  // but 11 dB is a requirement here and must not depend on an undocumented
  // default. The HAL call has no failure return (void), so init cannot fail
  // at runtime; the false path exists for the stub contract on boards
  // without the ADC.
  analogSetAttenuation(ADC_11db);
  s_batteryOk = true;
  return true;
}

uint16_t batteryReadMv(void) {
  if (!s_batteryOk) return 0;
  uint32_t sum = 0;
  for (int i = 0; i < BAT_ADC_SAMPLES; i++) {
    sum += analogReadMilliVolts(BAT_ADC_PIN);
  }
  uint32_t mv = sum / BAT_ADC_SAMPLES;
  // configLoad() clamps the ratio to 1.0-5.0 (default 2.0); max here is
  // ~3100 mV x 5.0 = 15.5 V, well inside uint16_t.
  float ratio = configGet()->battery_divider_ratio;
  return (uint16_t)(mv * ratio + 0.5f);
}

// Percent map shared by batteryPercent() and batteryDebugDump() so the dump
// line stays self-consistent (percent derived from the dumped pack mV).
static uint8_t batPercentFromMv(uint32_t mv) {
  if (mv <= BAT_MV_EMPTY) return 0;
  if (mv >= BAT_MV_FULL) return 100;
  return (uint8_t)(((mv - BAT_MV_EMPTY) * 100u) /
                   (BAT_MV_FULL - BAT_MV_EMPTY));
}

uint8_t batteryPercent(void) {
  return batPercentFromMv(batteryReadMv());
}

void batteryDebugDump(void) {
  if (!s_batteryOk) {
    Serial.println("[BAT] ADC not initialised");
    return;
  }
  // One dump = one consistent sample set: raw counts (analogRead, no
  // calibration) and calibrated pin mV (analogReadMilliVolts) averaged over
  // the same 8 samples; pack mV and percent derive from that same average.
  uint32_t raw_sum = 0, mv_sum = 0;
  for (int i = 0; i < BAT_ADC_SAMPLES; i++) {
    raw_sum += (uint32_t)analogRead(BAT_ADC_PIN);
    mv_sum += analogReadMilliVolts(BAT_ADC_PIN);
  }
  uint32_t raw_avg = raw_sum / BAT_ADC_SAMPLES;
  uint32_t mv_avg = mv_sum / BAT_ADC_SAMPLES;
  float ratio = configGet()->battery_divider_ratio;
  uint32_t pack_mv = (uint32_t)(mv_avg * ratio + 0.5f);
  Serial.printf("[BAT] raw=%u pin_mV=%u pack_mV=%u ratio=%.2f pct=%u%%\n",
                (unsigned)raw_avg, (unsigned)mv_avg, (unsigned)pack_mv,
                ratio, (unsigned)batPercentFromMv(pack_mv));
}

#else  // !BOARD_HAS_BATTERY_ADC - XIAO envs: no battery sense. Call sites
       // are capability-gated, so these stubs are never referenced and stay
       // out of the link (footprint-identical builds).

bool batteryInit(void) { return false; }

uint16_t batteryReadMv(void) { return 0; }

uint8_t batteryPercent(void) { return 0; }

void batteryDebugDump(void) {}

#endif  // BOARD_HAS_BATTERY_ADC