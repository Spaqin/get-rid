#include "board.h"

#if BUZZER_DRIVER == BUZZER_DRIVER_I2S
// ---- E32N28P: ES8311 codec control (I2C, playback-only) -------------------
// Extracted verbatim from audio.cpp (audio-debug refactor): the ES8311 lives
// on the E32N28P I2S audio path only. On every other platform this TU is an
// empty compile-to-nothing unit; es8311.h provides the no-op stubs there.
#include <Arduino.h>
// ES8311 codec control bus - deliberately the core hal, NOT <Wire.h>:
// PlatformIO's LDF scans #include lines textually (preprocessor conditionals
// are invisible to it), so <Wire.h> here would also link the Wire library and
// the I2C driver stack into the XIAO (TONE) firmware, breaking its
// byte-identical build requirement (spec §8). esp32-hal-i2c.h is core code
// (always compiled into libFrameworkArduino, no LDF needed) and is exactly
// what Wire.cpp calls internally - same bus behavior, zero footprint in
// builds that never touch the codec.
#include <esp32-hal-i2c.h>
#include "es8311.h"

// Warn-once for codec bring-up failures (same style and message text as
// audio's own warn-once; keeps the "audio: " boot-log prefix, spec §4.4/§4.5).
static bool s_es8311_warned = false;
static void es8311WarnOnce(const char *msg) {
  if (!s_es8311_warned) {
    s_es8311_warned = true;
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
  // 6. 0X05 = 0X00: DIV_CLKDAC[3:0] = 0 => dac_mclk = dig_mclk = 256 x fs
  //    (divider = register value + 1; es8311.md 0X05). The vendor UG
  //    configuration examples and esp_codec_dev (hardware-verified loud
  //    boards) both run the DAC modulator at full MCLK. Our earlier
  //    0X03 (64 x fs, derived from the DAC_OSR = 16 default) was the
  //    last untested output-side clock delta vs the loud reference -
  //    changed 2026-12-24 as a diagnostic. DIV_CLKADC[7:4] = 0 either
  //    way (no ADC path). 0X06-0X08 stay at defaults: master-mode
  //    dividers, irrelevant in slave mode (0X06 default 0X03 and 0X08
  //    default 0XFF already equal the library's written values).
  // 7. 0X09 = 0X0C: SDP in - left channel to DAC (SEL = 0), unmuted, normal
  //    polarity, 16-bit word length (WL = 3), I2S format (FMT = 0).
  // 8. 0X0A left at its power-on default: playback-only, the codec's SDP out
  //    (toward the ADC side) is unused (hardware feedback 2026-12-22).
  // 9. 0X0B = 0X00 and 0X0C = 0X00: clear the power-up stage A/B/C state so
  //    the internal sequence starts clean (esp-adf es8311.c practice;
  //    es8311.md 0X0B/0X0C power-up timing).
  // 10. 0X0D = 0X32: analog power - PDN_ANA(7) = 0, PDN_IBIASGEN(6) = 0
  //     (analog + bias on), PDN_ADCBIASGEN(5) = 1, PDN_ADCVERFGEN(4) = 1
  //     (ADC bias/reference down - no ADC path), PDN_DACVREFGEN(3) = 0
  //     (DAC reference on), PDN_VREF(2) = 0 (internal reference OFF -
  //     esp_codec_dev runs 0x0D = 0x01, i.e. this bit clear; f2191ea's
  //     ENREFR/PDN_VREF-on hypothesis never fixed the level - reverted
  //     2026-12-24), VMIDSEL[1:0] = 2 (normal VMID).
  // 11. 0X12 = 0X00: PDN_DAC(1) = 0 => DAC core enabled; ENREFR(0) = 0 -
  //     DAC output reference circuits OFF. esp_codec_dev (hardware-
  //     verified, loud boards) plays with ENREFR = 0 (es8311_start);
  //     f2191ea's ENREFR = 1 was a hypothesis that never fixed the
  //     level - reverted 2026-12-24 (es8311.md 0X12).
  // 12. 0X13 = 0X10: HPSW(4) = 1 - HP drive. RETEST 2026-12-25: this is
  //     the ONLY output-path register that differs from the loud library
  //     reference (es8311_open writes 0X13 = 0X10 unconditionally; 0X10,
  //     0X11, 0X12 all already match). The earlier rejection (user test
  //     2026-12-22, "HP drive barely audible") ran on a pre-0x05-fix /
  //     pre-PA-settle / pre-full-scale-beep baseline and is not
  //     trustworthy. HYPOTHESIS - the board amp is fed from the HP node,
  //     so line-out drive leaves it ~40 dB weak (user estimate); not yet
  //     confirmed on the corrected baseline. UG: analog output path =
  //     DAC -> volume -> fully differential output + headphone amp
  //     (es8311.md 0X13).
  // 13. >= 50 ms VMID / power-up settle.
  // 14. 0X31 = 0X00: DAC_DSMMUTE(6) = 0, DAC_DEMMUTE(5) = 0 - explicit
  //     unmute (both are already 0 at power-on, es8311.md 0X31).
  // 15. 0X32 = 0XD7: DAC_VOLUME = +12 dB (0.5 dB/step; UG 11.3 range
  //     -95.5..+32 dB). Diagnostic 2026-12-25: the corrected baseline
  //     (PA settle + 0x05=0x00 + full-scale beeps) is still ear-level,
  //     and the library reference ran its DAC at only ~-5 dB (test board
  //     set_out_vol(90) over the {0->-50, 100->0} default curve). This
  //     tests whether the analog chain responds to digital headroom at
  //     all: clearly louder => chain responds, set the final operating
  //     point by ear; no change => the limit is the analog output stage /
  //     PA, i.e. hardware parity with the reference. (59df221's +32 dB
  //     ran on a pre-settle baseline; its result was never recorded.)
  //     Speaker stress is acceptable for short beeps; back off once
  //     audibility is confirmed. User volume stays ESP32-side.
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
  if (!es8311_write_reg(0x05, 0x00)) return false;  // DAC MCLK div = 1 (256*fs, library value)
  if (!es8311_write_reg(0x09, 0x0C)) return false;  // SDP in: 16-bit I2S
  if (!es8311_write_reg(0x10, 0x1F)) return false;  // IBIAS_SW[3:2] = 3: max analog bias (library value)
  if (!es8311_write_reg(0x11, 0x7F)) return false;  // VSEL[6:0] = 0x7F (library value; DS: internal use)
  if (!es8311_write_reg(0x0B, 0x00)) return false;  // power-up state A/B clear
  if (!es8311_write_reg(0x0C, 0x00)) return false;  // power-up state C clear
  if (!es8311_write_reg(0x0D, 0x32)) return false;  // analog + DAC VREF on, internal ref off
  if (!es8311_write_reg(0x12, 0x00)) return false;  // DAC on, ENREFR off (library value)
  if (!es8311_write_reg(0x13, 0x10)) return false;  // HP drive (retest)
  delay(50);                                        // VMID settle
  if (!es8311_write_reg(0x31, 0x00)) return false;  // unmute DAC
  if (!es8311_write_reg(0x32, 0xD7)) return false;  // +12 dB diagnostic
  if (!es8311_write_reg(0x37, 0x48)) return false;  // soft ramp + EQ bypass
  return true;
}

// Probe + configure (spec §5). Returns false (warning already out) when the
// codec is absent or the sequence NACKs; callers degrade gracefully (§4.4).
bool es8311_init(void) {
  // Codec control bus (was inline in audioInit before the extraction):
  // port 0, standard 100 kHz, generous 100 ms timeout (see defines above).
  if (i2cInit(ES8311_I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN, ES8311_I2C_CLK_HZ) != ESP_OK) {
    es8311WarnOnce("I2C bus init failed - codec control disabled");
    return false;  // I2S still works; analog path dead (§4.4)
  }
  if (!es8311_probe()) return false;  // warned inside; codec stays absent
  // Diagnostic bus scan (2026-12-24): log every other I2C device ACK in
  // 0x08-0x77 so a missed component (smart amp, mixer, EEPROM...) cannot
  // hide. Non-fatal and codec-independent: the probe above already found
  // and verified the ES8311; this only enriches the boot log.
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    if (i2cWrite(ES8311_I2C_PORT, addr, NULL, 0, ES8311_I2C_TIMEOUT_MS) == ESP_OK) {
      Serial.printf("audio: I2C bus scan: ACK 0x%02X%s\n", addr,
                    addr == s_es8311_addr ? " (ES8311)" : "");
    }
  }
  s_es8311_present = true;
  if (!es8311_init_seq()) {
    s_es8311_present = false;  // NACK mid-sequence: codec unusable (§4.4)
    es8311WarnOnce("ES8311 init failed - analog path dead");
    return false;
  }
  // One success line (spec §4.5): codec address + chip ID, boot-log style.
  Serial.printf("audio: ES8311 at 0x%02X (id %02X/%02X ver %02X)\n",
                s_es8311_addr, s_es8311_id1, s_es8311_id2, s_es8311_id3);
  // Read back every writable register the sequence set (bring-up ask
  // 2026-12-22): a mismatch means a lost I2C write or a masked register.
  // 0X00 (RESET) is excluded - self-clearing, not a readback target.
  static const uint8_t wr[][2] = {
    {0x01, 0x37}, {0x02, 0x00}, {0x05, 0x00}, {0x09, 0x0C}, {0x0B, 0x00},
    {0x0C, 0x00}, {0x0D, 0x32}, {0x10, 0x1F}, {0x11, 0x7F}, {0x12, 0x00},
    {0x13, 0x10}, {0x31, 0x00}, {0x32, 0xD7}, {0x37, 0x48},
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
void es8311_set_dac_volume(uint8_t v) {
  if (!s_es8311_present) return;
  es8311_write_reg(0X32, v);  // best effort; the bus was verified at init
}

// Mute/unmute the DAC output (spec §5): 0X31 DAC_DSMMUTE(6)/DAC_DEMMUTE(5).
// Recommended in audioOff() before the amp is disabled (speaker pop);
// audioOff() has no callers today, so nothing mutes mid-session in practice.
void es8311_mute(bool on) {
  if (!s_es8311_present) return;
  es8311_write_reg(0X31, on ? 0X60 : 0X00);  // DSMMUTE|DEMMUTE : unmuted
}

// Per-rate hook (spec §4.3/§5): MCLK = 256 x fs at every rate, so the
// MCLK/LRCK ratio is constant and the codec needs no reconfiguration - do
// not add codec calls to audioPlayWav(). Intentional no-op stub; implement
// only if open item C (hardware pitch/speed errors at non-44.1 kHz rates)
// shows it is needed.
void es8311_set_sample_rate(uint32_t hz) {
  (void)hz;
}

#else
// No ES8311 on this platform (E32N28P only): empty TU; stubs live in es8311.h.
#endif
