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
// ES8311 codec control bus - deliberately the core hal, NOT <Wire.h>:
// PlatformIO's LDF scans #include lines textually (preprocessor conditionals
// are invisible to it), so <Wire.h> here would also link the Wire library and
// the I2C driver stack into the XIAO (TONE) firmware, breaking its
// byte-identical build requirement (spec §8). esp32-hal-i2c.h is core code
// (always compiled into libFrameworkArduino, no LDF needed) and is exactly
// what Wire.cpp calls internally - same bus behavior, zero footprint in
// builds that never touch the codec.
#include <esp32-hal-i2c.h>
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

// ---- ES8311 codec control (I2C, playback-only) ------------------------------
// The ESP32-S3 is the I2S master and the codec is an I2S slave fed by MCLK
// at 256 x fs at every rate, so the MCLK/LRCK ratio is constant and no
// per-rate codec reconfiguration is needed (spec §4.3) - see
// es8311_set_sample_rate() below. Every register address/value below comes
// from es8311.md (uppercase 0X, as in the datasheet headers); the power-up
// sequence is spec §4.2. Failure handling (spec §4.4): a failed probe or
// sequence warns once, marks the codec absent and leaves audioInit()
// returning true - I2S keeps working and only the analog path is dead.
// Never crash, never retry.

// Expected chip ID (es8311.md 0XFD/0XFE/0XFF headers: CHIP_ID1 = 0x83,
// CHIP_ID2 = 0x11. CHIP_VER (0XFF) is a silicon revision: datasheet
// default 0x00, this board's chip reports 0x01 - informational only,
// never fatal (identity is ID1/ID2).
#define ES8311_CHIP_ID1 0X83
#define ES8311_CHIP_ID2 0X11
#define ES8311_CHIP_VER 0X00

// I2C bus (E32N28P.txt: IIC SDA = IO16, SCL = IO15). Port 0 is I2C_NUM_0 -
// the port Arduino Wire binds by default. Standard 100 kHz mode; 100 ms per
// transaction (a register write is 2 bytes - generous margin). NACKs come
// back fast, so the 0X08-0X77 probe scan stays quick with no codec present.
#define ES8311_I2C_PORT       0
#define ES8311_I2C_CLK_HZ     100000
#define ES8311_I2C_TIMEOUT_MS 100

static uint8_t s_es8311_addr = 0X00;   // 7-bit ACK address found by probe
static bool s_es8311_present = false;  // codec identified and configured
static uint8_t s_es8311_id1 = 0X00;    // chip ID registers 0XFD/0XFE/0XFF
static uint8_t s_es8311_id2 = 0X00;
static uint8_t s_es8311_id3 = 0X00;

// One register write (es8311.md convention: register addresses uppercase 0X).
// hal i2cWrite: START, addr+W, reg, val, STOP - the same transaction shape
// as Wire beginTransmission/write/write/endTransmission (Wire.cpp calls this
// very hal function internally).
static bool es8311_write_reg(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = { reg, val };
  return i2cWrite(ES8311_I2C_PORT, s_es8311_addr, buf, sizeof(buf),
                  ES8311_I2C_TIMEOUT_MS) == ESP_OK;
}

// One register read: set the register pointer, then read 1 byte with a
// repeated start (no STOP in between). i2cWriteReadNonStop issues exactly
// that transaction (START, addr+W, reg, START, addr+R, val, STOP) - the same
// shape as the bundled ES8388 example (structure only; its registers belong
// to a different chip and are never reused here).
static bool es8311_read_reg(uint8_t reg, uint8_t *out) {
  uint8_t val = 0X00;
  size_t nread = 0;
  if (i2cWriteReadNonStop(ES8311_I2C_PORT, s_es8311_addr, &reg, 1, &val, 1,
                          ES8311_I2C_TIMEOUT_MS, &nread) != ESP_OK) {
    return false;
  }
  if (nread != 1) return false;
  *out = val;
  return true;
}

// Probe (spec §4.1): scan 7-bit addresses 0x18 and 0x19, log every ACK, then
// read the chip ID at the acknowledged address (expected 0X18, CE strap low
// per E32N28P.txt - confirmed here, not assumed). On ID mismatch or no ACK:
// one warning (the values read are logged), the codec stays absent and the
// caller degrades gracefully. Returns true only when the chip ID matches.
static bool es8311_probe(void) {
  for (uint8_t addr = 0x18; addr <= 0x19; addr++) {
    // Address ACK probe: zero-length i2cWrite takes the hal's
    // i2c_master_probe path - no data bytes on the bus, safe on any target.
    if (i2cWrite(ES8311_I2C_PORT, addr, NULL, 0, ES8311_I2C_TIMEOUT_MS) != ESP_OK) {
      continue;  // no ACK at this address
    }
    Serial.printf("audio: I2C ACK 0x%02X\n", addr);
    uint8_t id1 = 0x00, id2 = 0x00, id3 = 0x00;
    s_es8311_addr = addr;
    if (!es8311_read_reg(0xFD, &id1) || !es8311_read_reg(0xFE, &id2) ||
        !es8311_read_reg(0xFF, &id3)) {
      Serial.printf("audio: ES8311 probe: I2C read failed at 0x%02X\n", addr);
      s_es8311_addr = 0x00;
      return false;
    }
    s_es8311_id1 = id1;
    s_es8311_id2 = id2;
    s_es8311_id3 = id3;
    if (id1 != ES8311_CHIP_ID1 || id2 != ES8311_CHIP_ID2) {
      // Log what was read (spec §4.1), then refuse to drive a non-ES8311.
      Serial.printf("audio: ES8311 chip ID mismatch at 0x%02X (id %02X/%02X "
                    "ver %02X, want %02X/%02X ver %02X)\n",
                    addr, id1, id2, id3,
                    ES8311_CHIP_ID1, ES8311_CHIP_ID2, ES8311_CHIP_VER);
      s_es8311_addr = 0x00;
      return false;
    }
    return true;  // ES8311 identified
  }
  Serial.printf("audio: ES8311 probe: no I2C device ACK in 0x18-0x19\n");
  s_es8311_addr = 0x00;
  return false;
}

// Power-up / playback-only configuration (spec §4.2; every value cited from
// es8311.md, hardware feedback 2026-12-22 folded in). The amp (PA) stays off
// throughout - audioInit() enables it only after this returns (spec §5).
// Any NACK aborts the sequence with one warning. MCLK (GPIO4) is already
// toggling when this runs: audioInit() calls s_i2s.begin() first, and the
// codec's internal power-up state machine is clocked from MCLK (slave mode).
static bool es8311_init_seq(void) {
  // 1. 0X00 = 0X1F: assert all resets (RST_DIG/RST_CMG/RST_MST/RST_ADC_DIG/
  //    RST_DAC_DIG = 1, the power-on default state, es8311.md 0X00).
  // 2. >= 10 ms settle.
  // 3. 0X00 = 0X80: CSM_ON = 1, resets released, slave mode (MSC = 0),
  //    internal power-up sequence enabled (SEQ_DIS = 0).
  // 4. 0X01 = 0X37: MCLK_ON(5), BCLK_ON(4), CLKDAC_ON(2), ANACLKADC_ON(1),
  //    ANACLKDAC_ON(0) on; CLKADC_ON(3) off (playback only); MCLK_SEL(7) = 0
  //    (MCLK from the MCLK pin, es8311.md 0X01).
  // 5. 0X02 = 0X00: DIV_PRE = 0, MULT_PRE = 0 => dig_mclk = MCLK = 256 x fs
  //    (es8311.md 0X02).
  // 6. 0X05 = 0X03: DIV_CLKDAC[3:0] = 3 => dac_mclk = dig_mclk / (3 + 1) =
  //    64 x fs, matching the DAC_OSR default of 16 (64 x fs, es8311.md 0X04;
  //    divider = register value + 1). Open item B: the alternative
  //    (0X04 = 0X40, 0X05 = 0X00) is hardware-decided.
  // 7. 0X09 = 0X0C: SDP in - left channel to DAC (SEL = 0), unmuted, normal
  //    polarity, 16-bit word length (WL = 3), I2S format (FMT = 0).
  // 8. 0X0A left at its power-on default: playback-only, the codec's SDP out
  //    (toward the ADC side) is unused (hardware feedback 2026-12-22).
  // 9. 0X0B = 0X00 and 0X0C = 0X00: clear the power-up stage A/B/C state so
  //    the internal sequence starts clean (esp-adf es8311.c practice;
  //    es8311.md 0X0B/0X0C power-up timing).
  // 10. 0X0D = 0X36: analog power - PDN_ANA(7) = 0, PDN_IBIASGEN(6) = 0
  //     (analog + bias on), PDN_ADCBIASGEN(5) = 1, PDN_ADCVERFGEN(4) = 1
  //     (ADC bias/reference down - no ADC path), PDN_DACVREFGEN(3) = 0 (DAC
  //     reference on), PDN_VREF(2) = 1 (internal reference on, default),
  //     VMIDSEL[1:0] = 2 (normal VMID operation).
  // 11. 0X12 = 0X01: PDN_DAC(1) = 0 => DAC core enabled AND ENREFR(0) = 1
  //     => internal reference circuits for the DAC OUTPUT enabled (the
  //     power-on default 0 disables them, es8311.md 0X12).
  // 12. 0X13 = 0X00: HPSW(4) = 0 - line-out drive (es8311.md 0X13); the
  //     board amp taps the line-out node. HP drive (0X10) was tried first
  //     and left the level barely audible (user test 2026-12-22).
  // 13. >= 50 ms VMID / power-up settle.
  // 14. 0X31 = 0X00: DAC_DSMMUTE(6) = 0, DAC_DEMMUTE(5) = 0 - explicit
  //     unmute (both are already 0 at power-on, es8311.md 0X31).
  // 15. 0X32 = 0XFF: DAC_VOLUME = +32 dB - diagnostic level test (0.5 dB/
  //     step); 0XBF = 0 dB was barely audible even with ENREFR on, so the
  //     analog chain needs digital headroom to prove itself (es8311.md 0X32).
  // 16. 0X37 = 0X48: DAC_RAMPRATE[7:4] = 4 (0.25 dB / 32 LRCK soft ramp,
  //     open item D pop protection); DAC_EQBYPASS(3) = 1 preserves the
  //     power-on default (es8311.md 0X37 header DEFAULT 0000 1000).
  // Register 0X36 is reserved (empty bit table in es8311.md) - never write.
  // DRC (0X34/0X35), DACEQ (0X38+), ADC (0X15+) and ADCEQ (0X1E+) stay at
  // defaults; 0X06-0X08 (master-mode dividers) are irrelevant in slave mode.
  if (!es8311_write_reg(0x00, 0x1F)) return false;  // assert resets
  delay(10);
  if (!es8311_write_reg(0x00, 0x80)) return false;  // release resets, CSM_ON=1
  if (!es8311_write_reg(0x01, 0x37)) return false;  // clocks on (DAC path)
  if (!es8311_write_reg(0x02, 0x00)) return false;  // MCLK pre-div = 1
  if (!es8311_write_reg(0x05, 0x03)) return false;  // DAC MCLK div = 4 (64*fs)
  if (!es8311_write_reg(0x09, 0x0C)) return false;  // SDP in: 16-bit I2S
  if (!es8311_write_reg(0x0B, 0x00)) return false;  // power-up state A/B clear
  if (!es8311_write_reg(0x0C, 0x00)) return false;  // power-up state C clear
  if (!es8311_write_reg(0x0D, 0x36)) return false;  // analog + DAC VREF on
  if (!es8311_write_reg(0x12, 0x01)) return false;  // DAC core + output ref on
  if (!es8311_write_reg(0x13, 0x00)) return false;  // line-out drive
  delay(50);                                        // VMID settle
  if (!es8311_write_reg(0x31, 0x00)) return false;  // unmute DAC
  if (!es8311_write_reg(0x32, 0xFF)) return false;  // +32 dB diagnostic
  if (!es8311_write_reg(0x37, 0x48)) return false;  // soft ramp + EQ bypass
  return true;
}

// Probe + configure (spec §5). Returns false (warning already out) when the
// codec is absent or the sequence NACKs; callers degrade gracefully (§4.4).
static bool es8311_init(void) {
  if (!es8311_probe()) return false;  // warned inside; codec stays absent
  s_es8311_present = true;
  if (!es8311_init_seq()) {
    s_es8311_present = false;  // NACK mid-sequence: codec unusable (§4.4)
    audioWarnOnce("ES8311 init failed - analog path dead");
    return false;
  }
  // One success line (spec §4.5): codec address + chip ID, boot-log style.
  Serial.printf("audio: ES8311 at 0x%02X (id %02X/%02X ver %02X)\n",
                s_es8311_addr, s_es8311_id1, s_es8311_id2, s_es8311_id3);
  // Read back every writable register the sequence set (bring-up ask
  // 2026-12-22): a mismatch means a lost I2C write or a masked register.
  // 0X00 (RESET) is excluded - self-clearing, not a readback target.
  static const uint8_t wr[][2] = {
    {0x01, 0x37}, {0x02, 0x00}, {0x05, 0x03}, {0x09, 0x0C}, {0x0B, 0x00},
    {0x0C, 0x00}, {0x0D, 0x36}, {0x12, 0x01}, {0x13, 0x00}, {0x31, 0x00},
    {0x32, 0xFF}, {0x37, 0x48},
  };
  unsigned ok = 0;
  for (unsigned i = 0; i < sizeof(wr) / sizeof(wr[0]); i++) {
    uint8_t got = 0x00;
    if (es8311_read_reg(wr[i][0], &got) && got == wr[i][1]) {
      ok++;
      continue;
    }
    Serial.printf("audio: ES8311 readback 0x%02X: wrote %02X, read %02X\n",
                  wr[i][0], wr[i][1], got);
  }
  Serial.printf("audio: ES8311 reg readback %u/%u OK\n", ok,
                (unsigned)(sizeof(wr) / sizeof(wr[0])));
  return true;
}

// Runtime volume hook (spec §5): 0X32 DAC_VOLUME, 0.5 dB/step, 0XBF = 0 dB.
// Init sets 0 dB; user volume stays ESP32-side (beep amplitude scaling in
// audioBeep) - this helper exists so volume can move codec-side later
// without rework. Intentionally unused until then.
static void es8311_set_dac_volume(uint8_t v) {
  if (!s_es8311_present) return;
  es8311_write_reg(0X32, v);  // best effort; the bus was verified at init
}

// Mute/unmute the DAC output (spec §5): 0X31 DAC_DSMMUTE(6)/DAC_DEMMUTE(5).
// Recommended in audioOff() before the amp is disabled (speaker pop);
// audioOff() has no callers today, so nothing mutes mid-session in practice.
static void es8311_mute(bool on) {
  if (!s_es8311_present) return;
  es8311_write_reg(0X31, on ? 0X60 : 0X00);  // DSMMUTE|DEMMUTE : unmuted
}

// Per-rate hook (spec §4.3/§5): MCLK = 256 x fs at every rate, so the
// MCLK/LRCK ratio is constant and the codec needs no reconfiguration - do
// not add codec calls to audioPlayWav(). Intentional no-op stub; implement
// only if open item C (hardware pitch/speed errors at non-44.1 kHz rates)
// shows it is needed.
static void es8311_set_sample_rate(uint32_t hz) {
  (void)hz;
}

bool audioInit(void) {
  // PA enable: LOW = amp enabled. The amp stays OFF (HIGH) here and only
  // goes low around actual sound (audioBeep / audioPlayWav), so the idle
  // state is true silence instead of the codec's noise floor (user report
  // 2026-12-22). Every failure path leaves the amp disabled, as before.
  pinMode(I2S_PA_PIN, OUTPUT);
  digitalWrite(I2S_PA_PIN, HIGH);  // amp off during bring-up
  s_i2s.setPins(I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, -1, I2S_MCLK_PIN);
  if (!s_i2s.begin(I2S_MODE_STD, s_i2s_rate, I2S_DATA_BIT_WIDTH_16BIT,
                   I2S_SLOT_MODE_MONO)) {
    audioWarnOnce("I2S init failed - beeps disabled");
    return false;  // amp stays HIGH (disabled), same end state as before
  }
  s_audio_ready = true;
  // Codec bring-up last (spec §6): the ES8311 only steers the analog path.
  // If it is absent or misbehaves, es8311_init() warns once and audioInit()
  // still returns true - I2S keeps working, the analog path is simply dead
  // (§4.4). Success steers the codec only; the amp is gated per sound.
  if (i2cInit(ES8311_I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN, ES8311_I2C_CLK_HZ) != ESP_OK) {
    audioWarnOnce("I2C bus init failed - codec control disabled");
    return true;  // I2S still works; analog path dead (§4.4)
  }
  es8311_init();  // steers the codec only; amp stays off until sound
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
  // Amp gate: PA low only while sound is actually generated (user request
  // 2026-12-22); a zero-volume beep stays silent with the amp off.
  if (amp > 0) digitalWrite(I2S_PA_PIN, LOW);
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