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