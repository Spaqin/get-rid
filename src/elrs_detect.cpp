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
#include "esp_heap_caps.h"      // heap_caps_malloc / MALLOC_CAP_SPIRAM (PSRAM staging)
#include "audio.h"              // audioBeep / audioPlayWav (Task 5 alert; WAV path F4)
#include "led.h"                // ledSetRgb / ledShow (Task 5 alert)
#include "config.h"             // elrs_scan_enable / elrs_audio_path (Task 6, F4)
#include "sd_card.h"            // sdMounted() - WAV playback gate (F4)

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

// Inverse of elrsTuneToChannel: the ROM call lands the RX on (2396 + channel)
// MHz plus a 400 kHz offset (set_rf_freq_offset(0, mhz, khz) is absolute -
// confirmed against rx_lo.h's {khz/1000, khz%1000} plan split), so
// channel = anchor - 2396.4 (2440.4 -> 44, 2441.4 -> 45). A wrong base here
// tunes into WiFi ch6 instead of the ELRS anchors - bench-verified
// 2026-12-31 (energy ~5e8 = WiFi signal, zero LoRa correlations).
static unsigned elrsChannelForAnchor(float anchorMhz) {
  return (unsigned)(anchorMhz - 2396.4f + 0.5f);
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

// ---------------------------------------------------------------------------
// Task 3: LoRa preamble correlator (clean-room).
//
// Format facts (published Semtech LoRa; the ELRS LoRa subset is SF5..SF8 at
// BW = ELRS_LORA_BW_HZ): every symbol is one full up-chirp sweeping the
// bandwidth over the symbol period Ts = 2^SF / BW; the preamble is a run of
// up-chirp symbols. This correlator decimates the raw dump window to
// ELRS_ANALYSIS_RATE_HZ complex samples, RMS-normalizes it, and for each SF
// slides a quadratic-phase up-chirp reference across the window. Per-symbol
// correlation magnitudes feed a consecutive-run gate (ELRS_CORR_MIN_RUN);
// a PHASES-step rotation sweep over a TAPS-symbol template covers CFO within
// ELRS_CFO_LIMIT_HZ. Boolean presence only - no decode, no CRC, no UID.
// ---------------------------------------------------------------------------

#define ELRS_RAW_DUMP_RATE_HZ 16000000.0f // Task 2 rate_divider=6 dump path (bench-confirm)
#define ELRS_PI_F 3.14159265358979f

// Samples per LoRa symbol at the analysis rate (Ts = 2^SF / BW).
static unsigned elrsSymbolSamples(unsigned sf) {
  const float ts = (float)(1u << sf) / ELRS_LORA_BW_HZ;
  unsigned n = (unsigned)(ts * ELRS_ANALYSIS_RATE_HZ + 0.5f);
  if (n < 4u) n = 4u;
  return n;
}

// Decimate the raw 32-bit IQ window (I in the low half, per Task 2's packing
// convention) to ELRS_ANALYSIS_RATE_HZ by taking one sample per stride group.
// Appends at `offset` so multiple sub-captures can stitch into one analysis
// buffer (the 64 KiB aperture holds ~1 ms at 16 MS/s; an attempt stitches up
// to ELRS_SUBCAPS_PER_ATTEMPT dumps). Returns samples written (0 = unusable).
#define ELRS_DECIM_MAX 6144u // 3 sub-captures x (16380 raw words / stride 8)
static unsigned elrsDecimateAppend(const uint32_t *iq, unsigned words,
                                   unsigned offset, float *outRe, float *outIm,
                                   unsigned maxOut) {
  const unsigned stride =
      (unsigned)(ELRS_RAW_DUMP_RATE_HZ / ELRS_ANALYSIS_RATE_HZ + 0.5f);
  if (stride == 0u || words < stride) return 0u;
  unsigned m = 0u;
  for (unsigned w = stride / 2u; w + stride / 2u < words && offset + m < maxOut;
       w += stride, m++) {
    const uint32_t word = iq[w];
    outRe[offset + m] = (float)(int32_t)(int16_t)(word & 0xffffu);
    outIm[offset + m] = (float)(int32_t)(int16_t)(word >> 16);
  }
  return m;
}

// In-place RMS normalization so the run-gate threshold is scale-free.
static void elrsNormalizeReIm(float *re, float *im, unsigned n) {
  if (n == 0u) return;
  double acc = 0.0;
  for (unsigned i = 0u; i < n; i++) {
    acc += (double)re[i] * re[i] + (double)im[i] * im[i];
  }
  const float rms = sqrtf((float)(acc / (2.0 * (double)n)));
  if (rms <= 1e-6f) return; // dead window - leave as-is; correlation will fail
  const float inv = 1.0f / rms;
  for (unsigned i = 0u; i < n; i++) {
    re[i] *= inv;
    im[i] *= inv;
  }
}

// Task 4 burst scratch (file scope: the burst path and the Task 3 entry share
// one allocation; internal SRAM only, no PSRAM).
#if defined(BOARD_HAS_PSRAM)
// PSRAM-resident decimation staging (E32N28P: 8 MB OPI PSRAM). Keeps ~48 KiB
// of internal SRAM for the BLE controller: bench crash 2026-12-31 - BLE_INIT
// "Malloc failed" when ELRS BSS + the 64 KiB IQ aperture reservation squeezed
// the ~131 KB internal heap (dram0 ends 0x3fcdb700). Boards without PSRAM
// keep the static arrays below (unchanged footprint).
static float *g_decRe = nullptr, *g_decIm = nullptr;
static bool elrsAllocDecBuffers(void) {
  g_decRe = (float *)heap_caps_malloc(ELRS_DECIM_MAX * sizeof(float),
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  g_decIm = (float *)heap_caps_malloc(ELRS_DECIM_MAX * sizeof(float),
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (g_decRe == nullptr || g_decIm == nullptr) {
    // Degrade the detector only - do NOT fall back to 48 KiB of internal SRAM,
    // that re-creates the BLE heap exhaustion this move fixes.
    Serial.println("ELRS rx: PSRAM alloc failed - detector disabled");
    return false;
  }
  return true;
}
#else
static float g_decRe[ELRS_DECIM_MAX], g_decIm[ELRS_DECIM_MAX];
#endif

// One up-chirp symbol reference: phase(n+1)-phase(n) = PI*k*(2n+1)/N - PI*k
// with k = BW/analysis-rate, so the instantaneous frequency sweeps
// -BW/2 .. +BW/2 across the symbol (centered on DC = the tuned anchor).
#define ELRS_REF_MAX 640u // SF8 at the analysis rate (~630), margin
static void elrsChirpRef(unsigned sf, float *re, float *im) {
  const unsigned n = elrsSymbolSamples(sf);
  const float k = ELRS_LORA_BW_HZ / ELRS_ANALYSIS_RATE_HZ;
  float phase = 0.0f;
  for (unsigned i = 0; i < n; i++) {
    re[i] = cosf(phase);
    im[i] = sinf(phase);
    phase += ELRS_PI_F * k * (2.0f * (float)i + 1.0f) / (float)n - ELRS_PI_F * k;
  }
}

// Diagnostics carried from the correlator to the "link present" serial line:
// the confirming anchor, LoRa SF, and margin (confirm magnitude / confThr,
// >= 1.0 when a burst reported a hit). Written by the burst/correlate path,
// read by elrsReportPresence. Diagnostic only - never a detection output.
static float g_corrAnchorMhz = 0.0f;
static unsigned g_corrSf = 0u;
static float g_corrMargin = 0.0f;

// Correlate a prepared (decimated + RMS-normalized) analysis buffer. True when
// any SF in the covered range shows a preamble run of >= ELRS_CORR_MIN_RUN
// symbols above threshold AND the PHASES-swept TAPS-symbol template sum
// confirms (CFO within CFO_LIMIT_HZ).
static bool elrsCorrelateBuffer(const float *decRe, const float *decIm,
                                unsigned m) {
  static float refRe[ELRS_REF_MAX], refIm[ELRS_REF_MAX];
  if (m == 0u) return false;
  for (unsigned sf = ELRS_LORA_MIN_SF; sf <= ELRS_LORA_MAX_SF; sf++) {
    const unsigned n = elrsSymbolSamples(sf);
    if (n > ELRS_REF_MAX) continue;
    const size_t need = (size_t)n * (ELRS_CORR_TAPS + 1u);
    if ((size_t)m < need) continue; // window too short for this SF
    elrsChirpRef(sf, refRe, refIm);
    const float thr = ELRS_CORR_THRESHOLD_FRAC * (float)n;
    const unsigned step = n / 8u ? n / 8u : 1u; // sub-symbol position slack
    // CFO phase advance per template symbol across the sweep.
    const float tsSym = (float)(1u << sf) / ELRS_LORA_BW_HZ;
    const float theta =
        2.0f * ELRS_PI_F * ELRS_CFO_LIMIT_HZ * tsSym / (float)ELRS_CORR_PHASES;
    for (unsigned s = 0; s + need <= (size_t)m; s += step) {
      // Pass 1: per-symbol magnitudes + best consecutive run.
      float symRe[ELRS_CORR_TAPS], symIm[ELRS_CORR_TAPS];
      unsigned run = 0u, bestRun = 0u;
      for (unsigned k = 0u; k < ELRS_CORR_TAPS; k++) {
        const unsigned base = s + k * n;
        float sr = 0.0f, si = 0.0f;
        for (unsigned i = 0u; i < n; i++) {
          const float xr = decRe[base + i], xi = decIm[base + i];
          sr += xr * refRe[i] + xi * refIm[i]; // x * conj(ref)
          si += xi * refRe[i] - xr * refIm[i];
        }
        symRe[k] = sr;
        symIm[k] = si;
        const float mag = sqrtf(sr * sr + si * si);
        if (mag >= thr) { run++; if (run > bestRun) bestRun = run; }
        else run = 0u;
      }
      if (bestRun < ELRS_CORR_MIN_RUN) continue;
      // Pass 2: CFO-rotated template-sum confirmation over the phase sweep.
      const float confThr = 0.5f * ELRS_CORR_THRESHOLD_FRAC *
                            (float)(ELRS_CORR_MIN_RUN * n);
      for (unsigned p = 0u; p < ELRS_CORR_PHASES; p++) {
        const float ph = theta * (float)p;
        float tr = 0.0f, ti = 0.0f;
        for (unsigned k = 0u; k < ELRS_CORR_TAPS; k++) {
          const float c = cosf(ph * (float)k), sn = sinf(ph * (float)k);
          tr += symRe[k] * c + symIm[k] * sn;
          ti += symIm[k] * c - symRe[k] * sn;
        }
        const float confMag = sqrtf(tr * tr + ti * ti);
        if (confMag >= confThr) {
          g_corrSf = sf;                    // diagnostic: confirming SF
          g_corrMargin = confMag / confThr; // diagnostic: margin over threshold
          return true;
        }
      }
    }
  }
  return false;
}

// Task 3 entry: decimate + normalize one raw window, then correlate.
static bool elrsCorrelateWindow(const uint32_t *iq, unsigned words) {
  const unsigned m =
      elrsDecimateAppend(iq, words, 0u, g_decRe, g_decIm, ELRS_DECIM_MAX);
  if (m == 0u) return false;
  elrsNormalizeReIm(g_decRe, g_decIm, m);
  return elrsCorrelateBuffer(g_decRe, g_decIm, m);
}

// ---------------------------------------------------------------------------
// Task 4: time-sliced burst scheduler.
//
// One 2.4 GHz radio is shared by WiFi promisc (ch 6), the BLE scan, and the
// raw-PHY dump; Espressif's COEX arbiter has no raw-PHY API, so bursts are
// app-time-sliced: raise elrsBurstActive (main.cpp gates the BLE scan and the
// channel hop on it), settle, then per attempt stitch sub-captures into the
// analysis buffer and correlate. The whole burst is deadline-bounded
// (ELRS_BURST_MAX_MS); the radio is handed back to the sniffer's home channel
// on every exit path. 4.x anchor primary, 3.x secondary, alternated across
// bursts. INT WDT: each dump masks interrupts ~1 ms (proven tolerant by the
// Task 2 boot self-test); the bounded burst keeps the idle task running.
// ---------------------------------------------------------------------------

#define ELRS_SUBCAPS_PER_ATTEMPT 3u // ~3 ms stitched per attempt (ELRS_WINDOW_MS note)

volatile bool elrsBurstActive = false; // single writer (this task); readers skip

// One capture attempt at the given anchor: tune, bring up RX, stitch up to
// ELRS_SUBCAPS_PER_ATTEMPT dumps into the analysis buffer, correlate. True =
// LoRa preamble run detected. Does NOT restore the channel (caller does).
static bool elrsTryAnchor(float anchorMhz, unsigned long deadlineUs) {
  const unsigned channel = elrsChannelForAnchor(anchorMhz);
  elrsTuneToChannel(channel);
  elrsRxBringUp();
  unsigned filled = 0u;
  for (unsigned cap = 0u; cap < ELRS_SUBCAPS_PER_ATTEMPT; cap++) {
    const unsigned words = elrsCaptureWindow(6u); // 16 MS/s hardware path
    if (words == 0u) break;
    filled += elrsDecimateAppend((const uint32_t *)ELRS_DUMP_APERTURE, words,
                                 filled, g_decRe, g_decIm, ELRS_DECIM_MAX);
    if (filled >= ELRS_DECIM_MAX) break;
    if (micros() > deadlineUs) break;
  }
  if (filled == 0u) return false;
  elrsNormalizeReIm(g_decRe, g_decIm, filled);
  return elrsCorrelateBuffer(g_decRe, g_decIm, filled);
}

// One bounded burst: up to ELRS_ATTEMPTS_PER_BURST attempts at the burst's
// anchor, deadline-checked between attempts; always restores ch 6.
// Returns true when any attempt correlated a LoRa preamble run.
static bool elrsRunBurst(void) {
  const unsigned long deadlineUs =
      micros() + (unsigned long)ELRS_BURST_MAX_MS * 1000ul;
  static bool use4x = true; // 4.x primary, 3.x secondary; alternate per burst
  const float anchor = use4x ? ELRS_ANCHOR_MHZ_4X : ELRS_ANCHOR_MHZ_3X;
  use4x = !use4x;
  g_corrAnchorMhz = anchor; // diagnostic: this burst's anchor (see report line)
  for (unsigned attempt = 0u; attempt < ELRS_ATTEMPTS_PER_BURST; attempt++) {
    if (micros() > deadlineUs) break;
    if (elrsTryAnchor(anchor, deadlineUs)) {
      esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE); // hand radio back
      return true;
    }
  }
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
  return false;
}

// Task 5: presence confirmation + transition output. "Present" requires TWO
// correlation hits inside ELRS_PRESENT_LATCH_MS (the confirmation window); a
// single burst hit is noise and does not latch (owner ruling 2026-12-31:
// N=2 within 15 s rejects the intermittent boot false alarm). Equivalent to
// "the second-most-recent hit is itself inside the window", so two timestamps
// suffice. Output is JSON-free with a distinct "ELRS:" prefix - never
// send_json_fast / sdLogLine / mesh-mapper (owner ruling: ELRS is not a
// RemoteID detection and must not enter the detection CSV/KML pipeline).
static volatile uint32_t g_hit1Ms = 0u; // most recent correlation hit
static volatile uint32_t g_hit2Ms = 0u; // second-most-recent hit (0 = none yet)
static bool g_wasPresent = false;

// Shared presence test (>=2 hits inside the window). Used by BOTH
// elrsReportPresence() and elrsDetectPresent() so the burst alert and the
// display indicator can never disagree. Reads one volatile 32-bit word
// (atomic on ESP32); the writer's two-word shift is only ever observed as
// old-or-new g_hit2Ms, both valid timestamps - no tearing.
static bool elrsPresentConfirmed(void) {
  const uint32_t now = millis();
  return g_hit2Ms != 0u &&
         (uint32_t)(now - g_hit2Ms) < ELRS_PRESENT_LATCH_MS;
}

static void elrsReportPresence(const bool hit) {
  if (hit) {
    // TEMP DIAGNOSTIC (flap-fix verification): log every correlation hit with
    // its margin. corr >= ~1.5x = real LoRa lock; ~1.0-1.3x = noise. One line
    // per burst max (<= ~3/sec). Remove after the fix is bench-verified.
    Serial.printf("ELRS: hit anchor=%.1fMHz sf=%u corr=%.2fx\n",
                  g_corrAnchorMhz, g_corrSf, g_corrMargin);
    // Ruling (flap fix 2026-12-31): only REAL-LOCK hits count toward the >=2
    // confirmation; noise-grade correlates must not be able to latch presence.
    // Paired with the widened ELRS_PRESENT_LATCH_MS (90 s) so a live link with
    // sparse catches stays present, while an idle channel still cannot false-alarm.
    if (g_corrMargin >= ELRS_CONFIRM_MARGIN_FRAC) {
      g_hit2Ms = g_hit1Ms; // shift: previous most-recent becomes second
      g_hit1Ms = millis();
    }
  }
  const bool present = elrsPresentConfirmed();
  if (present && !g_wasPresent) {
    g_wasPresent = true;
    Serial.printf("ELRS: link present (anchor=%.1fMHz sf=%u corr=%.2fx threshold)\n",
                  g_corrAnchorMhz, g_corrSf, g_corrMargin);
    // F4: optional per-config WAV alert (mirrors the RID detection pattern in
    // main.cpp): I2S boards with a card play elrs_audio_path; any failure or
    // absent/empty key falls back to the single beep. Compiles out on XIAO S3
    // (no BOARD_HAS_I2S_AUDIO, no SD) -> always beeps.
    bool wav_played = false;
#if defined(BOARD_HAS_I2S_AUDIO)
    if (sdMounted()) {
      const device_config_t *cfg = configGet();
      if (cfg && cfg->elrs_audio_path[0] != '\0') {
        wav_played = audioPlayWav(cfg->elrs_audio_path);
      }
    }
#endif
    if (!wav_played) {
      audioBeep(ELRS_ALERT_FREQ_HZ, ELRS_ALERT_MS); // single high beep (fallback)
    }
    static const uint8_t kAmber[3] = {255, 160, 0}; // distinct from red detect
    ledSetRgb(kAmber[0], kAmber[1], kAmber[2]);
    ledShow(kAmber);
  } else if (!present && g_wasPresent) {
    g_wasPresent = false;
    Serial.println("ELRS: link absent");
    ledOff(); // clear the amber LED set on present (was stuck solid on absent)
  }
}

// Burst period in ms: cached from config (elrs_period_s) at init; 0 (or an
// absent key) keeps the built-in ELRS_CHECK_INTERVAL_MS default.
static uint32_t s_elrsPeriodMs = ELRS_CHECK_INTERVAL_MS;

// Dedicated low-priority burst task (created by elrsDetectInit). Priority 0 =
// below every RemoteID task; the sniffer tasks mostly delay, so the burst gets
// CPU in practice (bench-verify; raise priority if bursts starve). Stack 6144:
// correlator scratch is file-scope static, so the stack stays shallow.
static void elrsDetectTask(void *parameter) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(s_elrsPeriodMs));
    elrsBurstActive = true;               // pause BLE scan + channel hop
    vTaskDelay(pdMS_TO_TICKS(20));        // settle: let owners observe the flag
    const bool hit = elrsRunBurst();      // bounded; restores ch 6 internally
    elrsBurstActive = false;              // RemoteID resumes next loop turn
    elrsReportPresence(hit);              // Task 5: latch + distinct output
  }
}

bool elrsDetectInit(void) {
  // Task 6: config toggle (default ON; E32N28P can opt out via /config.json).
  // XIAO S3 has no SD -> configLoad leaves the field at its default true.
  // configLoad() runs before this in setup() (main.cpp), so the defaults are
  // always established first.
  if (!configGet()->elrs_scan_enable) {
    Serial.println("ELRS: disabled by config (elrs_scan_enable=false)");
    return false;
  }
  // F2: burst period from config; 0 -> built-in ELRS_CHECK_INTERVAL_MS (300 ms).
  const uint16_t ps = configGet()->elrs_period_s;
  s_elrsPeriodMs = (ps == 0u) ? ELRS_CHECK_INTERVAL_MS : ((uint32_t)ps * 1000u);
#if defined(BOARD_HAS_PSRAM)
  // Decimation staging in PSRAM (see g_decRe declaration above). Runs before
  // the self-test; a failure disables only the detector, never BLE/WiFi.
  if (!elrsAllocDecBuffers()) return false;
#endif
  // Task 2 radio-path self-test. Runs once at boot, before the RemoteID
  // scan/hop tasks are created (main.cpp calls elrsDetectInit() above the
  // task-creation block), so it cannot race the channel hopper. Tune to the
  // ELRS 4.x sync anchor, capture one IQ window, report the anchor frequency
  // and captured word count, and hand the radio back to the RemoteID sniffer.
  // Task 4 adds the periodic burst scheduler below (both anchors, bounded
  // attempts, BLE/WiFi pause + resume).
  //
  // Note: words=0 means the capture path itself did not complete.
  const unsigned channel_4x = elrsChannelForAnchor(ELRS_ANCHOR_MHZ_4X); // 44
  elrsTuneToChannel(channel_4x);
  elrsRxBringUp();
  const unsigned words = elrsCaptureWindow(6u); // 16 MS/s hardware path
  if (words > 0u) {
    Serial.printf("ELRS rx: anchor=%.1fMHz words=%u\n",
                  ELRS_ANCHOR_MHZ_4X, words);
  } else {
    Serial.println("ELRS rx: capture failed (no IQ window; check radio path)");
  }
  // Return the radio to the RemoteID sniffer's home channel (CHANNEL_2_4GHZ = 6
  // in main.cpp). esp_wifi_set_channel reprograms the PHY and resyncs the driver
  // state after the direct LO tuning above.
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
  // Task 4: dedicated bounded burst task (see elrsDetectTask above).
  xTaskCreatePinnedToCore(elrsDetectTask, "elrsDetect", 6144, NULL, 0, NULL, 0);
  return true;
}

bool elrsDetectPresent(void) {
  // Task 5: live confirmation window. True when TWO correlation hits fall
  // inside ELRS_PRESENT_LATCH_MS (shared helper - the same expression the
  // burst alert uses, so indicator and alert can never disagree).
  return elrsPresentConfirmed();
}

#endif // BOARD_HAS_ELRS_DETECT