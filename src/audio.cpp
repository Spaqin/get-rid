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
#include <SD_MMC.h>  // F6: WAV file access (SD card)
#include "es8311.h"  // ES8311 codec control (E32N28P only; gated below)
#include "config.h"  // configGet()->volume (master volume -> codec DAC)

// Bundled ESP_I2S (core 3.3.13) has no global I2S object and no I2S_MODE_TX:
// TX-only is I2S_MODE_STD with din = -1 (see the framework Simple_tone
// example). The rate lives here (not a compile-time constant) so F6 WAV
// playback can update it to the file's sample rate.
static I2SClass s_i2s;
static uint32_t s_i2s_rate = 44100;
// Diagnostic 2026-12-24: wait this long after enabling the amp and
// before the first sample, so a PA soft-start ramp cannot swallow a
// short beep. The E32N28P board file names no PA chip, so the ramp is
// unknown; esp_codec_dev's own 10 s test tone hides any ramp, our
// 100-200 ms beeps do not. See audioBeep().
#define I2S_PA_SETTLE_MS 300
static bool s_audio_ready = false;
static bool s_warned = false;

static void audioWarnOnce(const char *msg) {
  if (!s_warned) {
    s_warned = true;
    Serial.printf("audio: %s\n", msg);
  }
}

// Config volume (0-100) -> ES8311 DAC_VOLUME register (0X32). Curve: the
// esp_codec_dev default ({0 -> -50 dB, 100 -> 0 dB}, linear in dB) - the
// curve the verified-loud reference ran; the register is linear 0.5 dB/step
// with 0XBF = 0 dB. vol 1..100 -> dB = -50 + vol/2 -> reg = 91 + vol
// (vol 100 -> 0XBF = 0 dB). vol 0 never reaches here: audioInit() disables
// the whole path at volume 0 first; the 0X00 below is just a defensive floor.
static uint8_t volToDacReg(uint8_t vol) {
  if (vol == 0) return 0x00;
  return (uint8_t)(91 + vol);
}

bool audioInit(void) {
  // PA enable: LOW = amp enabled. The amp stays OFF (HIGH) here and only
  // goes low around actual sound (audioBeep / audioPlayWav), so the idle
  // state is true silence instead of the codec's noise floor (user report
  // 2026-12-22). Every failure path leaves the amp disabled, as before.
  pinMode(I2S_PA_PIN, OUTPUT);
  digitalWrite(I2S_PA_PIN, HIGH);  // amp off during bring-up
  // volume 0 disables the audio path entirely (user request 2026-12-26):
  // no I2S TX, no codec bring-up, amp stays off. s_audio_ready stays false,
  // so beeps/WAV/audioOff are silent no-ops and the device keeps scanning.
  if (configGet()->volume == 0) {
    Serial.printf("audio: disabled (volume 0)\n");
    return false;  // amp stays HIGH (disabled), same end state as a failure
  }
  s_i2s.setPins(I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, -1, I2S_MCLK_PIN);
  if (!s_i2s.begin(I2S_MODE_STD, s_i2s_rate, I2S_DATA_BIT_WIDTH_16BIT,
                   I2S_SLOT_MODE_MONO)) {
    audioWarnOnce("I2S init failed - beeps disabled");
    return false;  // amp stays HIGH (disabled), same end state as before
  }
  s_audio_ready = true;
  // Codec bring-up last (spec §6): the ES8311 only steers the analog path.
  // es8311_init() owns the I2C bus init, probe and power-up sequence; on any
  // failure it warns once and audioInit() still returns true - I2S keeps
  // working, the analog path is simply dead (§4.4). Success steers the codec
  // only; the amp is gated per sound.
  es8311_init();  // steers the codec only; amp stays off until sound
  // User volume is codec-side (2026-12-26 task): map config "volume" (0-100)
  // to the ES8311 DAC_VOLUME register once, here. Beep and WAV samples are
  // always full scale; this register is the only output level control
  // (beep_volume and its software amplitude scaling are gone).
  es8311_set_dac_volume(volToDacReg(configGet()->volume));
  return true;
}

void audioBeep(uint16_t freq_hz, uint32_t duration_ms) {
  if (!s_audio_ready) return;  // init failed: silent no-op (warning already out)

  // Amplitude: always full scale (2026-12-26 task) - the beep carries no
  // software volume anymore; the output level is set solely by the ES8311
  // DAC_VOLUME register (config "volume", applied once in audioInit()).
  // The square wave below swings +/- amp, the most energy the DAC can emit.
  const int16_t amp = 32767;

  // Square wave via phase accumulator: flip sign every half period.
  // Half period = rate / (2 * freq) samples, integer, at least 1.
  if (freq_hz == 0) freq_hz = 1;
  uint32_t half_period = s_i2s_rate / (2U * (uint32_t)freq_hz);
  if (half_period == 0) half_period = 1;
  uint32_t total = (uint32_t)((uint64_t)s_i2s_rate * duration_ms / 1000U);

  static int16_t buf[512];  // 1 KB; generated in chunks, written until done
  // Amp gate: PA low only while sound is actually generated (user request
  // 2026-12-22). The beep is always full scale, so the gate is always on.
  if (amp > 0) digitalWrite(I2S_PA_PIN, LOW);
  // PA settle (diagnostic 2026-12-24, HYPOTHESIS - not yet confirmed):
  // the amp's enable-to-audio delay is unknown. esp_codec_dev's PA flow
  // has no delay either, but its reference tone is 10 s long, so a ramp
  // would be inaudible there; a 100-200 ms beep that starts the instant
  // the amp is enabled can be swallowed whole - which would explain
  // "the beep is always less audible than the WAV" (a long file loses
  // only its first milliseconds). If the beep level rises with this
  // delay, the PA ramp is confirmed: then tune I2S_PA_SETTLE_MS or keep
  // the amp permanently enabled instead of gating it per sound.
  if (amp > 0) delay(I2S_PA_SETTLE_MS);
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
  if (amp > 0) digitalWrite(I2S_PA_PIN, HIGH);  // amp gate closed
}

void audioOff(void) {
  if (!s_audio_ready) return;
  // Flush a short burst of zeros (write() blocks until the DMA has consumed
  // everything), then mute the codec and disable the amp (PA high) - muting
  // before the amp switch avoids a speaker pop (spec §5).
  static const int16_t zeros[64] = {0};
  s_i2s.write(zeros, sizeof(zeros));
  es8311_mute(true);
  digitalWrite(I2S_PA_PIN, HIGH);
}

// ---- F6: WAV playback (PCM 16-bit mono, per-file sample rate) --------------
// Minimal RIFF/WAVE parser: walks chunks sequentially (fmt must precede data
// per the RIFF spec) and accepts only PCM format 1 / 1 channel / 16-bit. The
// file's sample rate is applied with ESP_I2S configureTX() - the same
// reconfiguration path the library's own playWAV() uses - and the beep rate is
// restored afterwards, so s_i2s_rate always matches the hardware rate.

static bool wavReadExact(File &f, void *dst, size_t n) {
  uint8_t *p = (uint8_t *)dst;
  while (n > 0) {
    size_t got = f.read(p, n);
    if (got == 0) return false;  // EOF or read error
    p += got;
    n -= got;
  }
  return true;
}

static bool wavReadU16(File &f, uint16_t *out) {
  uint8_t b[2];
  if (!wavReadExact(f, b, sizeof(b))) return false;
  *out = (uint16_t)(b[0] | ((uint16_t)b[1] << 8));  // RIFF is little-endian
  return true;
}

static bool wavReadU32(File &f, uint32_t *out) {
  uint8_t b[4];
  if (!wavReadExact(f, b, sizeof(b))) return false;
  *out = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
        ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
  return true;
}

// Parse the RIFF/WAVE header: validate PCM/mono/16-bit and capture the sample
// rate and data chunk size. On success the file position is the first data
// byte. Returns false for anything else (caller falls back to beeps).
static bool wavParseHeader(File &f, uint32_t *out_rate, uint32_t *out_data_size) {
  char id[4];
  uint32_t sz;

  *out_rate = 0;
  *out_data_size = 0;

  if (!wavReadExact(f, id, sizeof(id)) || memcmp(id, "RIFF", 4) != 0) return false;
  if (!wavReadU32(f, &sz)) return false;  // RIFF chunk size: unused
  if (!wavReadExact(f, id, sizeof(id)) || memcmp(id, "WAVE", 4) != 0) return false;

  bool have_fmt = false;
  bool have_data = false;
  while (!have_data) {
    if (!wavReadExact(f, id, sizeof(id))) break;
    if (!wavReadU32(f, &sz)) break;
    if (memcmp(id, "fmt ", 4) == 0) {
      if (sz < 16) return false;  // truncated fmt chunk
      uint16_t tag, ch, align, bits;
      uint32_t rate, avg_bytes;
      if (!wavReadU16(f, &tag) || !wavReadU16(f, &ch)) return false;
      if (!wavReadU32(f, &rate) || !wavReadU32(f, &avg_bytes)) return false;
      if (!wavReadU16(f, &align) || !wavReadU16(f, &bits)) return false;
      // PCM (1), mono (1) and 16-bit only; avg_bytes/align are informational.
      if (tag != 1 || ch != 1 || bits != 16 || rate == 0) return false;
      if (sz > 16) {  // skip a fmt extension (cbSize); chunks are word-aligned
        uint32_t skip = sz - 16;
        f.seek(f.position() + skip + (skip & 1U));
      }
      *out_rate = rate;
      have_fmt = true;
    } else if (memcmp(id, "data", 4) == 0) {
      *out_data_size = sz;
      have_data = true;  // position is now the first data byte
    } else {
      f.seek(f.position() + sz + (sz & 1U));  // skip unknown chunk payload
    }
  }
  return have_fmt && have_data;
}

bool audioPlayWav(const char *sd_path) {
  if (!s_audio_ready) return false;  // I2S init failed: silent (warning already out)

  File f = SD_MMC.open(sd_path);
  if (!f) {
    Serial.printf("audio: WAV open failed: %s\n", sd_path);
    return false;
  }

  uint32_t rate = 0, data_size = 0;
  if (!wavParseHeader(f, &rate, &data_size) || data_size == 0) {
    f.close();
    Serial.printf("audio: WAV unplayable (PCM 16-bit mono required): %s\n", sd_path);
    return false;
  }

  // Honor the file's sample rate; restore the beep rate at the end.
  bool rate_changed = (rate != s_i2s_rate);
  if (rate_changed &&
      !s_i2s.configureTX(rate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
    f.close();
    Serial.printf("audio: WAV rate reconfig failed (%lu Hz): %s\n",
                  (unsigned long)rate, sd_path);
    return false;
  }
  if (rate_changed) s_i2s_rate = rate;  // keep s_i2s_rate == hardware rate

  // Stream the data chunk in 1 KB buffers; write() blocks until the DMA has
  // consumed each buffer, so SD reads and playback run in lockstep. A data
  // size of 0xFFFFFFFF (streaming WAV) simply plays until EOF.
  static uint8_t buf[1024];
  // Amp gate: PA low only while the file is streaming (user request
  // 2026-12-22); closed again right after the last write.
  digitalWrite(I2S_PA_PIN, LOW);
  uint32_t remaining = data_size;
  bool ok = true;
  while (remaining > 0) {
    uint32_t want = (remaining < sizeof(buf)) ? remaining : (uint32_t)sizeof(buf);
    size_t got = f.read(buf, want);
    if (got == 0) { ok = false; break; }  // truncated or read error
    s_i2s.write(buf, got);
    remaining -= (uint32_t)got;
  }
  f.close();
  digitalWrite(I2S_PA_PIN, HIGH);  // amp gate closed

  if (rate_changed) {
    s_i2s_rate = 44100;
    if (!s_i2s.configureTX(44100, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO, -1)) {
      Serial.printf("audio: WAV rate restore failed - beeps may be off-pitch\n");
    }
  }

  if (!ok) {
    Serial.printf("audio: WAV truncated or read error: %s\n", sd_path);
    return false;
  }
  return true;
}

#else
  #error "BUZZER_DRIVER not defined by the platform header (see board.h)"
#endif