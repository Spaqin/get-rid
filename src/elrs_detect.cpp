#include "board.h"  // capability macros (BOARD_HAS_ELRS_DETECT gate)
#include "elrs_detect.h"

// ELRS presence detection implementation (E32N28P + XIAO ESP32-S3).
// The whole body is capability-gated: on XIAO ESP32-C5 this TU compiles to
// nothing, keeping that board's RAM/flash footprint byte-identical (C5 is
// skipped — different radio). There is deliberately NO #else stub branch -
// a stub would link into the C5 build and change its footprint.
#if defined(BOARD_HAS_ELRS_DETECT)

#include "esp_wifi.h"           // esp_wifi_set_channel / WIFI_SECOND_CHAN_NONE (radio restore)
#include "heap_memory_layout.h" // SOC_RESERVE_MEMORY_REGION (public Apache-2.0 IDF API)

// ---------------------------------------------------------------------------
// ESP32-S3 Wi-Fi MAC raw ADC/IQ dump engine - clean-room re-implementation.
//
// The S3 Wi-Fi MAC can stream raw baseband IQ samples into a fixed 64 KiB
// internal-SRAM aperture when SRAM_OWNER_REG bits[3:0] (MAC dump usage) select
// the aperture and a control register is kicked. The CPU then reads the
// aperture. No public IDF 5.5 API exposes this (there is no esp_adc_dump and no
// raw-IQ promisc-sniffer callback in the 5.5 tree), so this register-level path
// is the only raw-PHY IQ capture route on the S3 under IDF 5.5.
//
// Register addresses / call sequences below are hardware facts of the S3 MAC
// dump engine, re-derived for this task; no GPL source is copied or linked. The
// only external symbols used are public Espressif ones resolved from the pinned
// toolchain: set_chanfreq / set_rf_freq_offset (libphy.a) and the rom_pbus_* /
// rom_set_rxclk_en ROM helpers (esp32s3.rom.ld).
// ---------------------------------------------------------------------------

#define ELRS_DUMP_CTRL_REG    0x60033d5cu // dump control/status: bit31 enable, bit19 trigger, bit18 done
#define ELRS_DUMP_PACK_REG    0x60033d90u // dump pack/AGC configuration
#define ELRS_SRAM_OWNER_REG   0x600c101cu // SRAM master arbitration; bits[3:0] = MAC dump usage
#define ELRS_DUMP_USAGE_MAC   4u          // usage code 4 -> 64 KiB MAC IQ aperture at 0x3fcd0000
#define ELRS_DUMP_APERTURE    ((volatile uint32_t *)0x3fcd0000u)
#define ELRS_DUMP_APERTURE_WORDS 16380u   // 64 KiB / 4 B minus a small safety margin
#define ELRS_DUMP_SENTINEL    0xa5a0055au
#define ELRS_DUMP_CTRL_ENABLE 0x80000000u
#define ELRS_DUMP_CTRL_TRIGGER (1u << 19)
#define ELRS_DUMP_CTRL_DONE   (1u << 18)
#define ELRS_DUMP_TIMEOUT_US  20000       // bounded poll; the dump itself is ~1 ms at 16 MS/s

// Keep the aperture out of the heap for the whole run: the MAC writes IQ samples
// here directly during a capture, so the allocator must never hand it out. The
// entry lands in .reserved_memory_address and is subtracted from the heap at
// startup (the current build already collects that section). Cost: 64 KiB less
// free internal SRAM - within the plan's internal-SRAM budget for the IQ window.
SOC_RESERVE_MEMORY_REGION(0x3fcd0000, 0x3fce0000, elrs_iq_aperture);

// ROM / PHY-library helpers. Signatures per the ESP32-S3 ROM; resolved at link
// time from esp32s3.rom.ld (ROM addresses) and libphy.a. Public Espressif
// symbols only.
extern "C" {
void rom_pbus_workmode(void);
void rom_pbus_xpd_rx_on(unsigned);
void rom_pbus_xpd_tx_off(void);
void rom_set_rxclk_en(unsigned);
void set_chanfreq(unsigned, unsigned);
void set_rf_freq_offset(unsigned, unsigned, int);
}

// Tune the S3 radio LO to ELRS 2.4 GHz channel `channel` (air frequency
// 2400.4 + channel MHz; ExpressLRS FHSS uses 80 channels from 2400.4 MHz at
// 1 MHz spacing). This is the proven ESP32-S3 invocation for the sub-raster
// ELRS grid: set the PLL base, then apply the fine LO offset. The reference
// ELRS receiver uses exactly this call per hop; the sync anchors are channel 40
// (ELRS 4.x, 2440.4 MHz) and channel 41 (ELRS 3.x, 2441.4 MHz).
static void elrsTuneToChannel(unsigned channel) {
  set_chanfreq(2412u, 0u);
  set_rf_freq_offset(0u, 2396u + channel, 400);
}

// Bring the RX path up for a raw dump (mirrors the proven S3 sequence): select
// PBUS work mode, power the RX chain, enable the RX clock, then settle.
static void elrsRxBringUp(void) {
  rom_pbus_workmode();
  rom_pbus_xpd_tx_off();
  rom_pbus_xpd_rx_on(1);
  rom_set_rxclk_en(1);
  delayMicroseconds(3000); // settle after the LO change
}

// Capture one raw IQ window into the reserved aperture. `rate_divider` is the
// MAC dump clock divisor (0 = fastest, 1 and 6 select the 16 MS/s hardware
// path). Returns the number of 32-bit IQ words captured, or 0 on failure or
// timeout. The SRAM owner register is saved and restored so normal operation
// resumes after the capture.
static unsigned elrsCaptureWindow(unsigned rate_divider) {
  if (rate_divider != 0u && rate_divider != 1u && rate_divider != 6u) return 0u;

  // Sentinel-fill so an incomplete dump is detectable afterwards.
  for (unsigned i = 0; i < ELRS_DUMP_APERTURE_WORDS; i++)
    ELRS_DUMP_APERTURE[i] = ELRS_DUMP_SENTINEL;

  const uint32_t owner = *(volatile uint32_t *)ELRS_SRAM_OWNER_REG;
  const uint32_t n = ELRS_DUMP_APERTURE_WORDS;
  const uint32_t rate_bits =
      (rate_divider == 1u) ? (1u << 15) : (rate_divider == 6u) ? (1u << 16) : 0u;

  *(volatile uint32_t *)ELRS_DUMP_CTRL_REG = 0u;
  // Pack/AGC configuration (reference production defaults: rx_pack = 0, rx_agc = 0).
  *(volatile uint32_t *)ELRS_DUMP_PACK_REG = (1u << 6) | (2u << 12) | (3u << 18);
  // Hand the 64 KiB aperture to the MAC (MAC_DUMP_USAGE = 4).
  *(volatile uint32_t *)ELRS_SRAM_OWNER_REG = (owner & ~15u) | ELRS_DUMP_USAGE_MAC;

  const uint32_t ctrl = ELRS_DUMP_CTRL_ENABLE | rate_bits | n;
  *(volatile uint32_t *)ELRS_DUMP_CTRL_REG = ctrl;
  *(volatile uint32_t *)ELRS_DUMP_CTRL_REG = ctrl | ELRS_DUMP_CTRL_TRIGGER; // trigger
  *(volatile uint32_t *)ELRS_DUMP_CTRL_REG = ctrl;

  // Bounded wait for the dump to complete (done bit), then stop and restore.
  const unsigned long start = micros();
  while ((*(volatile uint32_t *)ELRS_DUMP_CTRL_REG & ELRS_DUMP_CTRL_DONE) == 0u &&
         (unsigned long)(micros() - start) < ELRS_DUMP_TIMEOUT_US) {
  }
  const bool done = (*(volatile uint32_t *)ELRS_DUMP_CTRL_REG & ELRS_DUMP_CTRL_DONE) != 0u;

  *(volatile uint32_t *)ELRS_DUMP_CTRL_REG = 0u;        // stop the dump engine
  *(volatile uint32_t *)ELRS_SRAM_OWNER_REG = owner;    // restore SRAM arbitration

  if (!done) return 0u;
  // Verify the dump actually wrote the window (no sentinel left behind).
  for (unsigned i = 0; i < n; i++)
    if (ELRS_DUMP_APERTURE[i] == ELRS_DUMP_SENTINEL) return 0u;
  return n;
}

// Rough signal energy of the captured window: mean |IQ|^2. Each 32-bit dump word
// is treated as two sign-extended 16-bit components (I, Q). The exact raw-word
// packing is a hardware detail to confirm on the bench; a strong in-band signal
// raises this metric above the noise floor regardless of the precise bit layout,
// which is all the Task 2 radio-path diagnostic needs.
static float elrsWindowEnergy(unsigned words) {
  if (words == 0u) return 0.0f;
  double acc = 0.0;
  for (unsigned i = 0; i < words; i++) {
    const uint32_t w = ELRS_DUMP_APERTURE[i];
    const int32_t i_part = (int32_t)(int16_t)(w & 0xffffu);
    const int32_t q_part = (int32_t)(int16_t)(w >> 16);
    acc += (double)i_part * (double)i_part + (double)q_part * (double)q_part;
  }
  return (float)(acc / (double)words);
}

bool elrsDetectInit(void) {
  // Task 2 radio-path self-test. Runs once at boot, before the RemoteID
  // scan/hop tasks are created (main.cpp calls elrsDetectInit() above the
  // task-creation block), so it cannot race the channel hopper. Tune to the
  // ELRS 4.x sync anchor, capture one IQ window, report energy, and hand the
  // radio back to the RemoteID sniffer. Task 4 replaces this with the periodic
  // burst scheduler (both anchors, bounded attempts, BLE/WiFi pause + resume).
  //
  // Note: low energy at this anchor is NOT by itself a radio failure - it can
  // mean no ELRS link is present, or the link is on the other version's anchor
  // (ELRS 3.x uses channel 41 / 2441.4 MHz, the same mechanism). words=0 means
  // the capture path itself did not complete.
  const unsigned channel_4x = (unsigned)(ELRS_ANCHOR_MHZ_4X - 2400.4f + 0.5f); // 40
  elrsTuneToChannel(channel_4x);
  elrsRxBringUp();
  const unsigned words = elrsCaptureWindow(6u); // 16 MS/s hardware path
  const float energy = elrsWindowEnergy(words);
  if (words > 0u) {
    Serial.printf("ELRS rx: anchor=%.1fMHz energy=%.0f words=%u\n",
                  ELRS_ANCHOR_MHZ_4X, energy, words);
  } else {
    Serial.println("ELRS rx: capture failed (no IQ window; check radio path)");
  }
  // Return the radio to the RemoteID sniffer's home channel (CHANNEL_2_4GHZ = 6
  // in main.cpp). esp_wifi_set_channel reprograms the PHY and resyncs the driver
  // state after the direct LO tuning above.
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
  return true;
}

bool elrsDetectPresent(void) {
  return false; // Task 5 wires this to the burst correlator.
}

#endif // BOARD_HAS_ELRS_DETECT