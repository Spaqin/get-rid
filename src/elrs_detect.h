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
#define ELRS_ANALYSIS_RATE_HZ 2000000.0f // decimated complex rate for analysis
                                         // (>= signal BW + 2xCFO; the raw dump
                                         // rate is decimated down to this).