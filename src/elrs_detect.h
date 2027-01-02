#pragma once
#include <Arduino.h>

// ELRS presence detection - E32N28P + XIAO ESP32-S3 (BOARD_HAS_ELRS_DETECT).
// Detects the presence of a non-RemoteID ExpressLRS LoRa link on the 2.4 GHz
// sync anchor by time-sliced raw-PHY IQ capture + LoRa preamble correlation.
// Boolean presence only: no UID, no RC channels, no telemetry, no GPS.

// Returns true if the detector task started; false when unsupported/disabled.
bool elrsDetectInit(void);

// True while a link is latched present (refreshed on each burst hit).
bool elrsDetectPresent(void);

// ELRS 2.4 GHz frequency plan: air frequency = 2400.4 MHz + channel index n
// (n = 0..79, 1 MHz spacing; ExpressLRS FHSS.cpp regulatory config
// {2400400000 .. 2479400000, 80 channels}). The FHSS sync anchor is
// version-dependent:
//   ELRS 4.x: sync_channel = freq_count / 2     = 40 -> 2440.4 MHz
//   ELRS 3.x: sync_channel = freq_count / 2 + 1 = 41 -> 2441.4 MHz
// (one domain branch uses (channel + 1) % freq_count; both are probed).
#define ELRS_ANCHOR_MHZ_4X 2440.4f
#define ELRS_ANCHOR_MHZ_3X 2441.4f

// Task 3 correlator tunables (starting values from the published LoRa format;
// threshold / min-run are BENCH-TUNABLE via the hardware checklist - ship
// conservative defaults). SF5..SF8 cover the ELRS LoRa subset; the faster
// 4.x rates (FLRC) are an accepted, documented gap.
#define ELRS_LORA_BW_HZ      812500.0f   // analysis bandwidth
#define ELRS_LORA_MIN_SF     5           // SF5..SF8 cover the ELRS LoRa subset
#define ELRS_LORA_MAX_SF     8
#define ELRS_CORR_TAPS       8           // matched-filter taps (symbols per template)
#define ELRS_CORR_PHASES     64          // CFO phase-rotation steps
#define ELRS_CORR_MIN_RUN    5           // min preamble run to accept
#define ELRS_CFO_LIMIT_HZ    100000.0f   // CFO tolerance
// Supporting constants (additive; not in the plan's list of 7):
#define ELRS_CORR_THRESHOLD_FRAC 0.35f   // run-gate threshold, fraction of the
                                         // perfect-match magnitude (RMS-normalized)
                                         // window; bench-tune first.
// A correlate is a "real LoRa lock" at confirm margin >= this (confirm magnitude
// / confirm threshold); ~1.0-1.3x is noise. Only real-lock hits count toward the
// >=2-hits presence confirmation, so widening ELRS_PRESENT_LATCH_MS cannot
// reintroduce noise false alarms. Bench data 2026-12-31: real hits 2.4-3.9x,
// noise <=1.1x - a wide, unambiguous separation.
#define ELRS_CONFIRM_MARGIN_FRAC 1.5f
#define ELRS_ANALYSIS_RATE_HZ 2000000.0f // decimated complex rate for analysis
                                         // (>= signal BW + 2xCFO; the raw dump
                                         // rate is decimated down to this).

// Task 4 burst-scheduler constants (owner ruling: ~5 s between bursts).
#define ELRS_CHECK_INTERVAL_MS   300    // Built-in default between bursts (owner ruling 2026-12-31: FHSS sync duty = 1.25%, 5 s cadence caught ~1-4%/burst); overridable via config.json "elrs_period_s" (seconds, 1-3600)
#define ELRS_BURST_MAX_MS        200    // hard ceiling per burst
#define ELRS_ATTEMPTS_PER_BURST  3      // recapture attempts (sync can be missed)
#define ELRS_WINDOW_MS           40     // per-attempt capture window (NOMINAL:
                                        // unreachable at 16 MS/s with the 64 KiB
                                        // aperture (~1 ms/dump); attempts stitch
                                        // up to 3 sub-captures (~3 ms). Extending
                                        // needs a slower dump clock or a larger
                                        // aperture - hardware-checklist item.)

// Set by the burst scheduler for the duration of a burst; main.cpp gates the
// BLE scan and the WiFi channel hop on it so the radio is not reprogrammed
// mid-burst. Volatile: cross-task coordination, no locking needed (single
// writer, readers only skip work).
extern volatile bool elrsBurstActive;

// Task 5: presence confirmation + alert constants. "Present" requires TWO
// real-lock correlation hits (margin >= ELRS_CONFIRM_MARGIN_FRAC) inside
// ELRS_PRESENT_LATCH_MS (the confirmation window); a single noise-grade hit
// does not latch. Alert is a single high beep + amber LED, distinct from the
// RemoteID 1000 Hz DETECT_FREQ sequence + red LED.
// Window history: 8 s single-hit latch (boot false alarms) -> 15 s + N=2
// (rejected noise but FLAPPED on a live link: a hopping TX caught by the ~3 ms
// eavesdrop window yields sparse hits ~20-35 s apart, so the second-most-recent
// hit aged out of the 15 s window between catches -> present/absent flapping).
// 90 s comfortably exceeds the inter-hit gap so a live link stays present;
// the margin gate keeps idle-channel noise from latching. (Owner ruling pending
// bench confirmation; widen further with a new ruling if any residual flap.)
#define ELRS_PRESENT_LATCH_MS 90000 // confirmation window (8 s -> 15 s -> 90 s)
#define ELRS_ALERT_FREQ_HZ    1600 // single beep (RemoteID detect = 1000 Hz)
#define ELRS_ALERT_MS         150