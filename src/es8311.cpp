#include "board.h"

#if BUZZER_DRIVER == BUZZER_DRIVER_I2S
// ---- E32N28P: ES8311 codec control (I2C, playback-only) -------------------
// Extracted verbatim from audio.cpp: the ES8311 lives
// on the E32N28P I2S audio path only. On every other platform this TU is an
// empty compile-to-nothing unit; es8311.h provides the no-op stubs there.
#include <Arduino.h>
// ES8311 codec control bus - deliberately the core hal, NOT <Wire.h>:
// PlatformIO's LDF scans #include lines textually (preprocessor conditionals
// are invisible to it), so <Wire.h> here would also link the Wire library and
// the I2C driver stack into the XIAO (TONE) firmware, breaking its
// byte-identical build requirement. esp32-hal-i2c.h is core code
// (always compiled into libFrameworkArduino, no LDF needed) and is exactly
// what Wire.cpp calls internally - same bus behavior, zero footprint in
// builds that never touch the codec.
#include <esp32-hal-i2c.h>
#include "es8311.h"

// Warn-once for codec bring-up failures (same style and message text as
// audio's own warn-once; keeps the "audio: " boot-log prefix).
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
// per-rate codec reconfiguration is needed.

// Expected chip ID (0xFD/0xFE/0xFF headers: CHIP_ID1 = 0x83,
// CHIP_ID2 = 0x11. CHIP_VER (0xFF) is a silicon revision: datasheet
// default 0x00, some chips report 0x01 - informational only
#define ES8311_CHIP_ID1 0x83
#define ES8311_CHIP_ID2 0x11
#define ES8311_CHIP_VER 0x00

// I2C bus (IIC SDA = IO16, SCL = IO15). Port 0 is I2C_NUM_0 -
// the port Arduino Wire binds by default. Standard 100 kHz mode; 100 ms per
// transaction (a register write is 2 bytes - generous margin).
#define ES8311_I2C_PORT       0
#define ES8311_I2C_CLK_HZ     100000
#define ES8311_I2C_TIMEOUT_MS 100

static uint8_t s_es8311_addr = 0x00;   // 7-bit ACK address found by probe
static bool s_es8311_present = false;  // codec identified and configured
static uint8_t s_es8311_id1 = 0x00;    // chip ID registers 0xFD/0xFE/0xFF
static uint8_t s_es8311_id2 = 0x00;
static uint8_t s_es8311_id3 = 0x00;

static bool es8311_write_reg(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = { reg, val };
  return i2cWrite(ES8311_I2C_PORT, s_es8311_addr, buf, sizeof(buf),
                  ES8311_I2C_TIMEOUT_MS) == ESP_OK;
}

static bool es8311_read_reg(uint8_t reg, uint8_t *out) {
  uint8_t val = 0x00;
  size_t nread = 0;
  if (i2cWriteReadNonStop(ES8311_I2C_PORT, s_es8311_addr, &reg, 1, &val, 1,
                          ES8311_I2C_TIMEOUT_MS, &nread) != ESP_OK) {
    return false;
  }
  if (nread != 1) return false;
  *out = val;
  return true;
}

// Probe: check if the codec is at 0x18 or 0x19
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
      // Log what was read, then refuse to drive a non-ES8311.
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

// Power-up / playback-only configuration. PA stays off
// throughout - audioInit() enables it only after this returns.
// MCLK (GPIO4) is already toggling when this runs.
static bool es8311_init_seq(void) {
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
  if (!es8311_write_reg(0x13, 0x10)) return false;  // HP drive
  delay(50);                                        // VMID settle
  if (!es8311_write_reg(0x31, 0x00)) return false;  // unmute DAC
  if (!es8311_write_reg(0x32, 0xBF)) return false;  // 0 dB power-on default (config volume applied by audioInit)
  if (!es8311_write_reg(0x37, 0x48)) return false;  // soft ramp + EQ bypass
  return true;
}

// Probe + configure. Returns false (warning already out) when the
// codec is absent or the sequence NACKs; callers degrade gracefully
bool es8311_init(void) {
  // Codec control bus port 0, 100 kHz, 100 ms 
  if (i2cInit(ES8311_I2C_PORT, I2C_SDA_PIN, I2C_SCL_PIN, ES8311_I2C_CLK_HZ) != ESP_OK) {
    es8311WarnOnce("I2C bus init failed - codec control disabled");
    return false;  // I2S still works; analog path dead
  }
  if (!es8311_probe()) return false;  // warned inside; codec stays absent
  s_es8311_present = true;
  if (!es8311_init_seq()) {
    s_es8311_present = false;  // NACK mid-sequence: codec unusable
    es8311WarnOnce("ES8311 init failed - analog path dead");
    return false;
  }
  // One success line: codec address + chip ID
  Serial.printf("audio: ES8311 at 0x%02X (id %02X/%02X ver %02X)\n",
                s_es8311_addr, s_es8311_id1, s_es8311_id2, s_es8311_id3);
  // Read back every writable register the sequence set
  static const uint8_t wr[][2] = {
    {0x01, 0x37}, {0x02, 0x00}, {0x05, 0x00}, {0x09, 0x0C}, {0x0B, 0x00},
    {0x0C, 0x00}, {0x0D, 0x32}, {0x10, 0x1F}, {0x11, 0x7F}, {0x12, 0x00},
    {0x13, 0x10}, {0x31, 0x00}, {0x32, 0xBF}, {0x37, 0x48},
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

// Runtime volume hook: 0x32 DAC_VOLUME, 0.5 dB/step, 0xBF = 0 dB.
// User volume is codec-side: audioInit() maps config "volume" (0-100)
//  to this register once after init; 0xBF is the power-on default.
void es8311_set_dac_volume(uint8_t v) {
  if (!s_es8311_present) return;
  es8311_write_reg(0x32, v);  // best effort; the bus was verified at init
}

// Mute/unmute the DAC output: 0x31 DAC_DSMMUTE(6)/DAC_DEMMUTE(5).
// Recommended in audioOff() before the amp is disabled (speaker pop);
// audioOff() has no callers today, so nothing mutes mid-session in practice.
void es8311_mute(bool on) {
  if (!s_es8311_present) return;
  es8311_write_reg(0x31, on ? 0x60 : 0x00);  // DSMMUTE|DEMMUTE : unmuted
}

#else
// No ES8311 on this platform (E32N28P only): empty TU; stubs live in es8311.h.
#endif
