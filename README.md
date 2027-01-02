# Get-RID

A project based on [Sky-Spy](https://github.com/colonelpanichacks/Sky-Spy) and [OUI-SPY](https://github.com/colonelpanichacks/OUI-SPY), but instead of using overpriced, featureless boards or custom overpriced boards, I opted to use a ~60CNY board from Taobao: E32N28P. This one has a screen, built-in speaker, SD card reader, and a battery connection. Same chipset - ESP32S3.

Xiao platforms are still supported.

The intentions are also a bit different - the purpose is to do data acquisition in the field with potential warnings, but keep the rest offline - found drones are saved to SD card.

**What Makes Get-RID Different:**
- Targets OpenDroneID protocol (ASTM F3411) instead of general BLE devices
- WiFi promiscuous mode scanning for WiFi-based RemoteID broadcasts
- JSON output format for mesh-mapper.py real-time visualization (and offline, from file TBD)
- Extracts GPS coordinates, altitude, speed, heading from drone telemetry
- Tracks operator/pilot location and drone identification
- Multi-drone tracking

Get-RID also features audio alerts with a non-blocking buzzer implementation running on a dedicated FreeRTOS task.

## Hardware Requirements

### Compatible Development Boards
- **Seeed Studio XIAO ESP32-S3** (Primary)
  - ESP32-S3 dual-core MCU @ 240MHz
  - 8MB Flash, 8MB PSRAM
  - WiFi & Bluetooth 5.0 (LE)
  - USB-C connectivity
  
- **Seeed Studio XIAO ESP32-C5** (Alternative, dual-band)
  - ESP32-C5 RISC-V MCU
  - Dual-band WiFi 6 (2.4 + 5 GHz) & Bluetooth LE

- **E32N28P (Recommended)** (ESP32-S3 module with addressable RGB)
  - ESP32-S3 dual-core LX7 MCU @ 240MHz
  - 16MB Flash, 8MB OPI PSRAM, 512KB SRAM
  - WiFi 2.4GHz & Bluetooth 5.0 (LE)
  - Onboard addressable RGB LED on IO42 (GRB) — primary status indicator
  - USB-C for serial
  - I2S buzzer (TBD)

### Buzzer Connection (Xiao boards)
- **Pin:** GPIO3 (D2) - PWM capable
- **Type:** Passive buzzer (requires PWM signal)
- **Connection:** Buzzer positive to GPIO3, negative to GND
- **Optional:** Add 100Ω resistor in series for volume control

## Features

### Drone Detection
- **Dual-Protocol Scanning:**
  - WiFi promiscuous mode (802.11 beacon/probe frames)
  - Bluetooth Low Energy (BLE) advertisements
- **OpenDroneID Protocol Support:**
  - Basic ID (drone serial/CAA registration)
  - Location data (GPS coordinates, altitude, speed, heading)
  - System data (operator location)
  - Operator ID
- **Multi-Drone Tracking:** Track multiple drones simultaneously across mesh-relayed detection nodes

### Audio Alerts (Non-Blocking)
- **Detection Alert:** 3 quick high-pitched beeps (1000 Hz) on first detection
- **Heartbeat:** Double beep (600 Hz) every 5 seconds while drone is in range
- **Auto-Stop:** Heartbeat stops after 7 seconds with no drone detected
- **Zero Latency:** Dedicated FreeRTOS task ensures buzzer never delays detection

### Audio Alerts (I2S — E32N28P)
- **Onboard I2S amp:** the E32N28P drives its built-in amp + speaker over I2S — IO1 amp enable (active low), IO4 MCLK, IO5 BCLK, IO7 LRCK, IO8 DOUT
- **Same sounds as XIAO:** detection (3 quick beeps), heartbeat (2 soft blips) and the boot tone use the same frequencies and durations as the XIAO `tone()` path — only the output stage differs
- **Volume:** `volume` (0–100, default 80) is the master output volume, applied through the ES8311 DAC; beeps and WAVs play at full scale and are scaled by this setting; `0` disables the audio path entirely
- **Per-drone WAV alerts:** a dronetype's `audio_path` points at a WAV on the card and replaces the detection beep when that MAC matches (OUI `oui` key, `"*"` wildcard fallback); an unmatched MAC or empty `audio_path` keeps the beeps
- **WAV requirements:** PCM (format 1), 16-bit, **mono**, any common sample rate — the I2S clock is reconfigured to the file's rate for playback and restored to 44100 Hz afterwards
- **WAV volume:** WAVs play at their recorded amplitude; the `volume` setting scales everything — beeps and WAV alike — through the codec DAC
- **Fallback:** a missing, corrupt, or unplayable WAV falls back to the beep sequence above (one console note per failure)
- **Boot chime:** `/audio/boot.wav` plays at boot when present — a no-drone test path for the WAV pipeline; otherwise the boot tone plays
- **XIAO boards:** keep the plain passive-buzzer `tone()` path, unchanged

### Visual Alerts (LED)
- **Detection:** red flash ×3, synced to the beep sequence
- **Heartbeat:** dim blue blips while a drone is in range
- **Boot:** single white flash (~250 ms) confirming the device is ready
- **Idle:** off
- XIAO boards blink their onboard plain LED with the same timing; the E32N28P drives its addressable RGB LED over hardware RMT (no CPU bit-banging, detection timing unaffected)

### LCD Display (E32N28P)
- **Onboard ILI9341V panel:** 320×240 color display shows the scanner state; `displaytype` selects `"text"` (default) or `"gui"` — unknown or absent values keep the text renderer
- **Text mode:** `Scanning...` with the last detection when idle, live drone data on detection (MAC, RSSI + band, ID, position, altitude/height, speed/heading, pilot GPS), and a `DRONE IN RANGE` heartbeat while a drone stays in range
- **GUI mode:** two panels — drone logo left, data right (manufacturer, model, drone lat/lon/alt, pilot lat/lon), with a `Get-RID` + state header and a last-seen MAC strip
- **Logos:** 24-bit BMP on the SD card via each dronetype's `graphic` path; entries match detections by MAC OUI (`oui` key, `"*"` wildcard fallback); a missing, corrupt, or non-24-bit file — or an unmatched MAC — falls back to a generic quadcopter icon + `--` labels
- **No framebuffer:** states are drawn directly to the panel from the buzzer task and main loop only (never inside BLE/WiFi callbacks), so detection timing is unaffected
- **Backlight:** `lcd_backlight` (0–100, default 100) sets the PWM duty at boot; `0` switches the backlight off while scanning continues

### Battery Monitor (E32N28P)
- **Voltage sensing:** the battery voltage is read from the IO9 ADC pin (11 dB attenuation, 8-sample average) through the board's voltage divider
- **Calibration without rebuilding:** `battery_divider_ratio` in `config.json` (float, 1.0–5.0, default 2.0) scales the reading — verify against a multimeter at the pack and adjust the key; no reflash needed
- **Charge mapping:** linear 3.30 V → 0 %, 4.20 V → 100 %, clamped
- **LCD bar:** top-right corner of the display — green above 60 %, yellow 30–60 %, red below 30 %, with ±2 % hysteresis so ADC noise cannot flicker the color; redrawn every 60 s and with every screen change
- **No USB detection:** the board has no USB-detect/charge-status pin, so the bar reflects the battery ADC only — there is no "on USB" indication
- **XIAO boards:** no battery sense; unchanged

### SD Card Configuration
- **Card:** FAT32-formatted microSD in the E32N28P's onboard slot (XIAO boards have no slot and ignore everything below); the card is never reformatted automatically
- **File:** `config.json` at the card root — every key is optional and unknown keys are ignored
- **Keys:**
  - `displaytype` — `"text"` (default) or `"gui"`
  - `led_brightness` — 0–100 (default 70)
  - `volume` — 0–100 (default 80; master output volume via the ES8311 DAC; beeps/WAV play at full scale)
  - `lcd_backlight` — 0–100 (default 100; E32N28P LCD backlight PWM duty, applied at boot; 0 = backlight off)
  - `log_system` — `"new"` (default) or `"append"`
  - `battery_divider_ratio` — 1.0–5.0 (default 2.0)
  - `dronetype[]` — up to 16 per-drone overrides, each with optional `oui`, `manufacturer`, `model`, `led_color` (`"#RRGGBB"`), `audio_path` (SD path), `graphic` (SD path, BMP 24-bit)
- **OUI matching:** `oui` is a hex MAC prefix (first 3 bytes; `:`/`-`/space separators optional, case-insensitive); `"*"` acts as a wildcard fallback; entries without `oui` are skipped for matching
- **Example:**
  ```json
  {
    "displaytype": "text",
    "led_brightness": 70,
    "volume": 80,
    "lcd_backlight": 100,
    "log_system": "new",
    "battery_divider_ratio": 2.0,
    "dronetype": [
      {
        "oui": "A4:C3:F0",
        "manufacturer": "DJI",
        "model": "Mavic 3",
        "led_color": "#FF0000",
        "audio_path": "/audio/mavic3.wav",
        "graphic": "/gfx/mavic3.bmp"
      },
      {
        "oui": "*",
        "manufacturer": "Generic",
        "model": "Unknown drone"
      }
    ]
  }
  ```
- **Safety:** no card / no `config.json` / malformed file → built-in defaults; the device boots and scans unaffected

### SD Logging
- **What gets logged:** with a card present, every drone-detection JSON line is appended to `Log-<N>` at the card root (no file extension), one JSON record per line — in addition to the unchanged UART output
- **File selection (`log_system`):** `"new"` (default) starts a fresh `Log-<N>` each boot, where N is one past the highest existing `Log-*` number; `"append"` reuses the latest existing `Log-N` (creating `Log-1` on an empty card)
- **Boot marker:** each session opens with one `{"status":"boot","board":"E32N28P"}` line
- **Naming:** the board has no RTC, so filenames carry no dates — numbering only
- **Degradation:** no card, or a write failure (card pulled / full) → one warning line, SD logging disables itself, UART scanning and output continue unaffected
- **No card at boot:** the display shows a red `SD CARD MISSING` warning on the scanning screen and logging stays disabled for the session — insert the card and reboot to enable it

### ELRS Presence Detection
- **What it detects:** the presence of a non-RemoteID ELRS LoRa link, by correlating its LoRa preamble on the 2.4 GHz sync anchor (2440.4 / 2441.4 MHz) — boolean only, no decode, no content, no UID
- **Boards:** E32N28P and XIAO ESP32-S3 (same ESP32-S3 radio); XIAO ESP32-C5 not supported (different radio)
- **Confirmation:** "present" requires at least 2 real-lock correlation hits (each at or above 1.5x the detection threshold) within a 90 s window, so a single noise hit cannot latch; the alert fires on the 2nd qualifying hit, and the LED + indicator clear once hits lapse past the window
- **Coexistence:** bounded bursts (≤ ~200 ms each, ≤ 3 attempts) on a low-priority task at a configurable cadence (default ~300 ms); the BLE scan and WiFi channel hop pause during a burst and resume after; RemoteID scanning stays live between bursts
- **Config:** in `/config.json` — `"elrs_scan_enable": false` disables it (default **on**); `"elrs_period_ms": N` sets the burst period in milliseconds (0 / absent = 300 ms; 1-3600000); `"elrs_audio_path": "/Alerts/elrs.wav"` sets an optional WAV alert (E32N28P only — needs I2S + SD; falls back to a beep). Config is only meaningful on the E32N28P — the XIAO S3 has no SD card, so ELRS always runs there with built-in defaults
- **Output:** JSON-free `ELRS: link present` (carrying anchor / SF / correlation-margin diagnostics) and `ELRS: link absent` serial lines, a single amber beep/LED alert, and a lower-right `FPV (ELRS)!` indicator on the E32N28P LCD (XIAO boards have no LCD); `mesh-mapper.py` intentionally does not match or log the `ELRS:` line (ELRS is not a RemoteID detection and never enters the detection CSV/KML)
- **Detection coverage:** LoRa SF5-SF7 (ELRS packet rates ~100-500 Hz). Not detected: FLRC / GFSK fast rates (4.x rates 0-3) and SF8 / 50 Hz (preamble longer than the capture window) — accepted design limits
- **Channel plan:** assumes the default ELRS anchors (4.x 2440.4 MHz / 3.x 2441.4 MHz); custom hop configs may shift them
- **Memory:** capture aperture lives in a reserved internal SRAM region; the 48 KiB decimation staging is allocated from PSRAM (E32N28P/S3) — allocation failure disables the detector rather than falling back to internal SRAM

### Thread-Safe Architecture
- **ISR-Safe Design:** All callbacks use critical sections for atomic flag updates
- **Race-Free Operation:** Mutex protection for all shared variables
- **Dual-Core Utilization:**
  - **Core 0:** WiFi promiscuous mode packet processing
  - **Core 1:** BLE scanning, JSON output, buzzer control

## Installation

### Prerequisites
1. **PlatformIO IDE** (VS Code extension) or **PlatformIO Core**
2. **USB-C cable** for programming and serial communication
3. **Passive buzzer** (optional, for audio alerts)

### Setup Steps

1. **Clone or download this repository**
   ```bash
   cd /path/to/get-rid
   ```

2. **Install dependencies** (automatic via PlatformIO)
   ```bash
   pio pkg install
   ```

3. **Build firmware**
   ```bash
   # For ESP32 N32P (recommended)
   pio run -e e32n28p

   # For ESP32-S3 (gay)
   pio run -e seeed_xiao_esp32s3
   
   # For ESP32-C5 (dual-band 2.4 + 5 GHz)
   pio run -e seeed_xiao_esp32c5
   ```

4. **Flash to device**
   ```bash
   # Auto-detects USB port
   pio run -e e32n28p -t upload
   ```

5. **Monitor serial output**
   ```bash
   pio device monitor -e e32n28p
   ```

## Usage

### Serial Output Format

The device outputs JSON data via USB serial. Each detected drone generates:

```json
{
  "mac": "aa:bb:cc:dd:ee:ff",
  "rssi": -45,
  "drone_lat": 37.7749,
  "drone_long": -122.4194,
  "drone_altitude": 120,
  "pilot_lat": 37.7750,
  "pilot_long": -122.4195,
  "basic_id": "1234567890ABCDEF"
}
```

### Field Descriptions
- `mac`: Drone's MAC address (WiFi or BLE)
- `rssi`: Signal strength in dBm (closer = higher)
- `drone_lat/drone_long`: Current drone GPS coordinates
- `drone_altitude`: Altitude above mean sea level (meters)
- `pilot_lat/pilot_long`: Operator/takeoff location
- `basic_id`: Drone serial number or registration ID

### Status Messages
```json
{"   [+] Device is active and scanning..."}
```
Sent every 60 seconds to confirm device operation.

### Integration with mesh-mapper.py

This scanner is designed as a USB serial data source for the mesh-mapper.py visualization tool:

1. **Install the Python dependencies**
   ```bash
   pip install -r requirements.txt
   ```

2. **Connect scanner** via USB

3. **Run mesh-mapper.py**
   ```bash
   python mesh-mapper.py
   ```
   The web interface comes up on port 5000; use `--web-port N` to move it.

4. **Pick the serial port** on the first-run screen at `/select_ports`, or click
   SKIP to go straight to the map. The choice is saved to `selected_ports.json`
   and reused on every later start.

5. **View real-time drone positions** on the map interface

### Offline Replay (SD Logs)

`Log-*` files copied off the SD card can be replayed through the map with no device connected. Detections are
queued at load — not emitted live — and applied one at a time, **as if current**: SD logs carry no timestamps,
so each stepped detection is stamped with the wall-clock time of the step and runs through the exact same
pipeline as a live arrival (FAA lookup, aliases, geofences, webhooks, CSV/KML logging all behave identically).

```bash
# One Log file
python mesh-mapper.py --replay /path/to/Log-1

# A folder of Log-* files — merged in numeric order (Log-2 before Log-10)
python mesh-mapper.py --replay /path/to/log-folder
```

- **Load report:** `replayed N detections from <file(s)> (skipped M bad lines)` — boot markers and malformed
  lines are skipped and counted
- **Step control:** click **STEP** on the replay badge, or press **s**, to apply the next detection — one per
  step, at the position recorded in the log
- **Badge:** `REPLAY i/N — <source>` shows how many queued detections have been applied and which Log file the
  current one came from, so replay state is never mistaken for live
- **Cleanup pause:** while the queue is not exhausted, stale-out handling is paused so stepped detections don't
  fade mid-session; it resumes automatically once the queue runs out
- **Live mode unchanged:** without `--replay`, mesh-mapper behaves exactly as before — and a live serial
  connection keeps working alongside a replay session
- An empty folder, or a file with no valid detection lines, loads cleanly with no session started

## Offline Maps

The interface is built to work with no internet. Everything the page loads -
Leaflet, MapLibre GL, Leaflet.draw, Socket.IO and the Orbitron font - is
vendored under `static/` and served by Flask off the local disk. Nothing is
fetched from a CDN, so the UI, your drone tracks, pilot positions, geofences
and telemetry all render fine on an air-gapped laptop.

### The tiles caveat

**Map tiles are the one part that is not bundled, and a fresh clone ships an
empty `tiles/` directory.** The eight built-in basemaps are online sources
(Esri, CartoDB, OSM, OpenTopoMap), so until you cache an area, the basemap is
the one thing still reaching for the network.

With no internet and no cached tiles you get a working map with a blank
background: markers, tracks and geofences draw correctly over empty space,
because those are computed from your own detections, not from the basemap.

**So cache the area before you leave.** Do it while you still have a
connection, and the map is genuinely self-contained in the field.

### Caching an area

From the running UI, open the **CACHE THIS AREA** panel in the sidebar: search
a place or pick a region preset, set the zoom range, and start the job. Or from
the command line:

```bash
# One area, satellite imagery, zoom 0-16
python tools/cache_tiles.py \
    --bbox -122.6 37.6 -122.3 37.9 \
    --zoom 0 16 \
    --source esriWorldImagery \
    --out tiles/bay_area.mbtiles

# Low-zoom global baseline, useful as a fallback everywhere
python tools/cache_tiles.py --preset world --source cartoDarkMatter --out tiles/

# Count the tiles without downloading them
python tools/cache_tiles.py --preset world --source all --out tiles/ --dry-run
```

Caching is resumable - re-running skips tiles already stored. Anything in
standard MBTiles format also works: drop the file into `tiles/` and refresh.

One thing the tool will not do for you: OpenStreetMap's main tile server
forbids bulk download, and nothing in the cacher enforces that - pass
`--source osmStandard` with a wide bbox and it will happily try. Use Esri or
CartoDB for anything large.

## Audio Alert Behavior

### Detection Sequence
1. **Drone detected** → 3 quick beeps (150ms each @ 1000 Hz)
2. **Stays in range** → Double beep every 5 seconds (100ms each @ 600 Hz)
3. **Out of range** → Heartbeat stops after 30 seconds of no detection

### Disabling Buzzer
To disable audio alerts, comment out line 377 in `main.cpp`:
```cpp
// xTaskCreatePinnedToCore(buzzerTask, "BuzzerTask", 4096, NULL, 1, NULL, 1);
```

## Technical Details

### Detection Methods

**WiFi Promiscuous Mode:**
- Listens on channel 6 (WiFi RemoteID standard channel)
- Captures beacon frames and probe requests
- Parses OpenDroneID NAN action frames
- Extracts vendor-specific information elements

**BLE Scanning:**
- Active scanning with 100ms interval
- Monitors ASTM F3411 RemoteID advertisements
- Service UUID: 0xFFFA (RemoteID identifier)
- 1-second scan duration with continuous operation

### Memory Usage
- **RAM:** 21.0% (68,928 / 327,680 bytes)
- **Flash:** 42.9% (1,433,678 / 3,342,336 bytes)
- **Stack Sizes:**
  - BLE Task: 10KB
  - WiFi Task: 10KB
  - Printer Task: 10KB
  - Buzzer Task: 4KB

### FreeRTOS Task Architecture

```
Core 0:                         Core 1:
┌──────────────────┐           ┌──────────────────┐
│ WiFi Process     │           │ BLE Scan Task    │
│ (Channel 6)      │           │ (1s intervals)   │
└────────┬─────────┘           └────────┬─────────┘
         │                              │
         └────────────┬─────────────────┘
                      │
            ┌─────────▼──────────┐
            │  ISR Callbacks     │
            │  (Set Flags)       │
            └─────────┬──────────┘
                      │
         ┌────────────┼────────────┐
         │            │            │
    ┌────▼─────┐ ┌───▼──────┐ ┌──▼────────┐
    │ Printer  │ │ Buzzer   │ │ Main Loop │
    │ Task     │ │ Task     │ │ (Monitor) │
    └──────────┘ └──────────┘ └───────────┘
```

## Development

### Project Structure
```
Get-RID/
├── src/
│   ├── main.cpp           # Main application code
│   ├── board.h            # Platform umbrella - pulls in the selected platform header
│   ├── platform/          # Per-board settings: one header per board
│   │   ├── xiao_esp32s3.h # XIAO ESP32-S3 (2.4 GHz) pins & features
│   │   └── xiao_esp32c5.h # XIAO ESP32-C5 (dual-band) pins & features
│   ├── opendroneid.h      # OpenDroneID protocol definitions
│   ├── opendroneid.c      # Protocol parsing functions
│   ├── odid_wifi.h        # WiFi-specific RemoteID structures
│   └── wifi.c             # WiFi helper functions
├── include/               # Additional headers (empty by default)
├── lib/                   # Project-specific libraries (empty by default)
├── test/                  # Unit tests (empty by default)
├── platformio.ini         # Build configuration
├── mesh-mapper.py         # Flask + Socket.IO web app (the map)
├── requirements.txt       # Python dependencies for the web app
├── tools/
│   └── cache_tiles.py     # Offline tile cacher (writes MBTiles)
├── static/                # Vendored UI assets - no CDN, works offline
│   ├── leaflet/           # Leaflet 1.9.4 + marker images
│   ├── maplibre/          # MapLibre GL + the Leaflet plugin
│   ├── leaflet-draw/      # Geofence drawing tools
│   ├── socketio/          # Socket.IO browser client
│   ├── fonts/             # Orbitron 400/700
│   └── styles/            # MapLibre vector style
├── tiles/                 # Your cached .mbtiles go here (empty on clone)
└── README.md              # This file
```

**Note:** Build artifacts (`.pio/`, `*.bin`, `*.elf`) are automatically generated during compilation and should not be committed to version control.

### Building for Different Boards

**ESP32-S3 (Default):**
```bash
pio run -e seeed_xiao_esp32s3 -t upload
```

**ESP32-C5 (dual-band 2.4 + 5 GHz):**
```bash
pio run -e seeed_xiao_esp32c5 -t upload
```

**New boards:** add `src/platform/<board>.h` defining the six board macros (`BOARD_NAME`, `BUZZER_PIN`, `LED_PIN`, `LED_INVERTED`, `DUAL_BAND_ENABLED`, `TASK_PINNING_ENABLED` - see `xiao_esp32s3.h` for the contract), include it from `src/board.h`, and add a `platformio.ini` env with `-DPLATFORM_<BOARD>`.

### Customization

**Change Buzzer Pin:**
Edit `BUZZER_PIN` in your board's header under `src/platform/` (e.g. `xiao_esp32s3.h`):
```cpp
#define BUZZER_PIN 3  // Change to your desired GPIO
```

**Adjust Heartbeat Interval:**
Edit line 397 in `main.cpp`:
```cpp
if (current_millis - last_heartbeat >= 5000) {  // Change 5000 to desired ms
```

**Modify Beep Frequencies:**
Edit lines 24-27 in `main.cpp`:
```cpp
#define DETECT_FREQ 1000      // Detection alert frequency (Hz)
#define HEARTBEAT_FREQ 600    // Heartbeat frequency (Hz)
#define DETECT_BEEP_DURATION 150   // Beep duration (ms)
#define HEARTBEAT_DURATION 100     // Heartbeat duration (ms)
```

## Troubleshooting

### No Drones Detected
- **Check antenna:** Ensure device has good WiFi/BLE reception
- **Verify RemoteID compliance:** Not all drones broadcast RemoteID
- **Check region:** RemoteID may not be mandated in your area
- **Distance:** Typical range is 200-500m depending on conditions

### Serial Port Not Found
```bash
# List available ports
pio device list

# Specify port manually
pio device monitor --port /dev/cu.usbmodem1101
```

### Build Errors
```bash
# Clean and rebuild
pio run -e seeed_xiao_esp32s3 -t clean
pio run -e seeed_xiao_esp32s3
```

### Buzzer Not Working
- **Check wiring:** GPIO3 to buzzer positive, GND to buzzer negative
- **Verify buzzer type:** Must be passive buzzer (not active)
- **Test with multimeter:** Should see PWM signal on GPIO3 during beeps
- **Check serial output:** Should see "Buzzer initialized on GPIO3" message





## Legal & Safety

### Regulations
- This device is a **passive receiver** only
- Does not transmit or interfere with drone operations
- Complies with FCC Part 15 (unlicensed receiver)
- **Check local laws** regarding RF monitoring

## Credits & License

### Based On
- **[OUI-SPY by Colonel Panic](https://github.com/colonelpanic8/oui-spy)** - Original BLE scanner with buzzer alerts and FreeRTOS architecture
- **OpenDroneID:** Open-source RemoteID protocol implementation
- **ASTM F3411:** Standard Specification for Remote ID and Tracking
- **[Hackster.io Article](https://www.hackster.io/news/colonel-panic-s-oui-spy-is-a-slick-bluetooth-low-energy-scanner-or-a-foxhunting-handset-c16927adad71)** - OUI-SPY project overview

All Get-RID firmware shares the same thread-safe, non-blocking buzzer architecture and professional FreeRTOS task design.

### Dependencies
- **Arduino Framework:** ESP32 Arduino Core v3.3.13 (platform pinned to release `55.03.313` in `platformio.ini` — core 4.x removed the classic BLE API this firmware uses)
- **ArduinoJson:** v6.21.6
- **ESP-IDF:** bundled with the pinned Arduino core
- **BLE Libraries:** bundled with Arduino core 3.x (`BLEDevice`/`BLEScan` API — provided by the framework, no `lib_deps` entry needed)

### License
MIT, see [LICENSE](LICENSE). The bundled OpenDroneID files (`opendroneid.c`, `opendroneid.h`, `odid_wifi.h`, `wifi.c`) are Copyright Intel Corporation and stay under the Apache License 2.0, as their headers state.

Provided as-is for educational and research purposes.



## Related Projects

### OUI-SPY Ecosystem
- **[OUI-SPY Main Project](https://github.com/colonelpanic8/oui-spy)** - Original BLE scanner with foxhunting mode
- **[OUI-SPY on Hackster.io](https://www.hackster.io/news/colonel-panic-s-oui-spy-is-a-slick-bluetooth-low-energy-scanner-or-a-foxhunting-handset-c16927adad71)** - Project overview and documentation



## Support

For issues, questions, or contributions:
- **OUI-SPY Hardware:** Refer to [Colonel Panic's original repository](https://github.com/colonelpanic8/oui-spy)
- **Drone RemoteID:** Check this fork's documentation
- Review troubleshooting section above
- Provide serial monitor output when reporting bugs
- Include board type and PlatformIO version



