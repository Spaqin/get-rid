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
      !s_i2s.configureTX(rate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO, -1)) {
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