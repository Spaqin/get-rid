#pragma once

// Shared decoded-drone record (F3). Moved verbatim out of main.cpp so the
// display layer (and later F4 GUI / F7 battery bar) can see the full
// definition without pulling in main.cpp. ODID_ID_SIZE comes from the
// vendored opendroneid.h (include-guarded).

#include <stdint.h>

#include "opendroneid.h"

// WiFi band enumeration for tracking detection source
enum WiFiBand {
  BAND_UNKNOWN = 0,
  BAND_2_4GHZ = 1,
  BAND_5GHZ = 2,
  BAND_BLE = 3
};

struct id_data {
  uint8_t  mac[6];
  int      rssi;
  uint32_t last_seen;
  char     op_id[ODID_ID_SIZE + 1];
  char     uav_id[ODID_ID_SIZE + 1];
  double   lat_d;
  double   long_d;
  double   base_lat_d;
  double   base_long_d;
  int      altitude_msl;
  int      height_agl;
  int      speed;
  int      heading;
  int      flag;
  WiFiBand band;           // Which band/protocol detected this drone
  uint8_t  channel;        // Channel where detected (for WiFi)
};