#include "audio.h"
#include "board.h"

#if BUZZER_DRIVER == BUZZER_DRIVER_TONE
// ---- XIAO: exactly the pre-F5 behavior -------------------------------------
// No <ESP_I2S.h> anywhere in this branch, so the I2S library never enters
// the XIAO link (LDF scans includes textually - see platformio.ini if the
// build gate shows ESP_I2S leaking in).
#include <Arduino.h>

bool audioInit(void) { return true; }

void audioBeep(uint16_t freq_hz, uint32_t duration_ms) {
  tone(BUZZER_PIN, freq_hz, duration_ms);
}

void audioOff(void) {
  // Passive piezo: tone() self-stops after its duration; nothing to power down.
}

#elif BUZZER_DRIVER == BUZZER_DRIVER_I2S
// ---- E32N28P: I2S amp + speaker --------------------------------------------
#include <Arduino.h>
#include <ESP_I2S.h>
#include "config.h"  // configGet()->beep_volume

// Bundled ESP_I2S (core 3.3.13) has no global I2S object and no I2S_MODE_TX:
// TX-only is I2S_MODE_STD with din = -1 (see the framework Simple_tone
// example). The rate lives here (not a compile-time constant) so F6 WAV
// playback can update it to the file's sample rate.
static I2SClass s_i2s;
static uint32_t s_i2s_rate = 44100;
static bool s_audio_ready = false;
static bool s_warned = false;

static void audioWarnOnce(const char *msg) {
  if (!s_warned) {
    s_warned = true;
    Serial.printf("audio: %s\n", msg);
  }
}

bool audioInit(void) {
  // PA enable first: LOW = amp enabled (spec §4). If I2S init fails we drive
  // it back HIGH so the amp stays disabled and the device runs silent.
  pinMode(I2S_PA_PIN, OUTPUT);
  digitalWrite(I2S_PA_PIN, LOW);
  s_i2s.setPins(I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, -1, I2S_MCLK_PIN);
  if (!s_i2s.begin(I2S_MODE_STD, s_i2s_rate, I2S_DATA_BIT_WIDTH_16BIT,
                   I2S_SLOT_MODE_MONO)) {
    digitalWrite(I2S_PA_PIN, HIGH);
    audioWarnOnce("I2S init failed - beeps disabled");
    return false;
  }
  s_audio_ready = true;
  return true;
}

void audioBeep(uint16_t freq_hz, uint32_t duration_ms) {
  if (!s_audio_ready) return;  // init failed: silent no-op (warning already out)

  // Amplitude from config beep_volume (0-100, clamped). vol=0 -> silence but
  // the duration is still consumed, so the beep rhythm is preserved.
  float vol = (float)configGet()->beep_volume;
  if (vol < 0.0f) vol = 0.0f;
  if (vol > 100.0f) vol = 100.0f;
  int16_t amp = (int16_t)((vol / 100.0f) * 32767.0f);
  if (amp > 32767) amp = 32767;  // clamp guards float rounding
  if (amp < 0) amp = 0;

  // Square wave via phase accumulator: flip sign every half period.
  // Half period = rate / (2 * freq) samples, integer, at least 1.
  if (freq_hz == 0) freq_hz = 1;
  uint32_t half_period = s_i2s_rate / (2U * (uint32_t)freq_hz);
  if (half_period == 0) half_period = 1;
  uint32_t total = (uint32_t)((uint64_t)s_i2s_rate * duration_ms / 1000U);

  static int16_t buf[512];  // 1 KB; generated in chunks, written until done
  uint32_t phase = 0;
  int16_t level = amp;  // start high
  while (total > 0) {
    uint32_t chunk = (total < 512) ? total : 512;
    for (uint32_t i = 0; i < chunk; i++) {
      buf[i] = level;
      if (++phase >= half_period) {
        phase = 0;
        level = -level;
      }
    }
    s_i2s.write(buf, chunk * sizeof(int16_t));
    total -= chunk;
  }
}

void audioOff(void) {
  if (!s_audio_ready) return;
  // Flush a short burst of zeros (write() blocks until the DMA has consumed
  // everything), then disable the amp: PA high.
  static const int16_t zeros[64] = {0};
  s_i2s.write(zeros, sizeof(zeros));
  digitalWrite(I2S_PA_PIN, HIGH);
}

#else
  #error "BUZZER_DRIVER not defined by the platform header (see board.h)"
#endif