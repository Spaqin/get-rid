// LCD text renderer (F3).
//
// Direct draws only - no full framebuffer (SRAM is tight with WiFi+BLE).
// Everything panel-specific lives behind BOARD_HAS_LCD: on the XIAO envs
// this TU compiles to stubs, and their call sites are gated too, so the
// stubs are never referenced and stay out of the link (footprint identical).
//
// Panel: 320x240 ILI9341 SPI TFT on custom pins (platform/e32n28p.h):
//   CS=IO10  D/C=IO46  SCLK=IO12  MOSI=IO11  MISO=IO13  BL=IO45 (active-high,
//   LEDC PWM dimmed from config "lcd_backlight" 0-100)
// No RST GPIO (shared with EN) -> Adafruit_ILI9341 software reset (rst = -1:
// begin() sends SWRESET 0x01 itself before the init sequence).
// Rotation 1 = 320x240 landscape; rotation 1 vs 3 verified on hardware.
//
// Concurrency: displayShowState() is called from buzzerTask/loop context
// only (both pinned to core 1 on this board) - never from BLE/WiFi callbacks.

#include "display.h"
// board.h MUST be included before the BOARD_HAS_LCD gate below: it is the
// file (via platform/<board>.h) that defines the macro. Including it inside
// the gated branch leaves the macro undefined at the #if and silently
// compiles the stub on every board.
#include "board.h"

#if defined(BOARD_HAS_LCD)

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include "config.h"  // configGet(): lcd_backlight (0-100) sets the PWM duty

// Backlight PWM: 5 kHz (above audible), 8-bit (0-255 duty steps). LEDC
// routes through the GPIO matrix to IO45; the buzzer's tone() holds a
// separate LEDC channel (ESP32-S3 has 6) - no conflict.
#define LCD_BL_PWM_FREQ_HZ 5000
#define LCD_BL_PWM_RES_BITS 8

// Hardware SPI on the default &SPI instance; CS/DC driven as plain GPIOs by
// the library; rst = -1 (no controllable reset pin -> software reset).
static Adafruit_ILI9341 tft(LCD_CS_PIN, LCD_DC_PIN, -1);

static bool s_displayOk = false;
static display_state_t s_currentState = DISPLAY_NO_DRONE;
static id_data s_lastUav;  // last-seen drone (HEARTBEAT passes uav == NULL)
static bool s_haveLastUav = false;

// --- helpers ---------------------------------------------------------------

static const char* bandName(WiFiBand band) {
  switch (band) {
    case BAND_2_4GHZ: return "2.4G";
    case BAND_5GHZ:   return "5G";
    case BAND_BLE:    return "BLE";
    default:          return "???";
  }
}

// "AA:BB:CC:DD:EE:FF" into buf (17 chars + NUL). snprintf truncates cleanly -
// lines never overflow the 320 px width at text size 2 (26 chars max).
static void formatMac(char* buf, size_t len, const uint8_t mac[6]) {
  snprintf(buf, len, "%02X:%02X:%02X:%02X:%02X:%02X",
           (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
           (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
}

// Boot splash (displayInit): title + board + scanning status.
static void drawSplash(void) {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.print("Get-RID");
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setCursor(4, 28);
  tft.print("Board: " BOARD_NAME);
  tft.setCursor(4, 52);
  tft.print("Scanning...");
}

// Scanning screen (DISPLAY_NO_DRONE): title bar + status + last-seen line.
static void drawScanning(void) {
  char mac[18];
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.print("Get-RID");
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setCursor(4, 28);
  tft.print("Scanning...");
  tft.setCursor(4, 52);
  tft.setTextColor(ILI9341_DARKGREY, ILI9341_BLACK);
  if (s_haveLastUav) {
    formatMac(mac, sizeof(mac), s_lastUav.mac);
    tft.print("Last: ");
    tft.print(mac);
  } else {
    tft.print("Last: --");
  }
}

// Drone data screen (DISPLAY_DRONE): MAC, RSSI, band, drone lat/lon/alt,
// pilot lat/lon. Every line via snprintf into a fixed buffer (clean
// truncation); at size 2 (12x16 px/char) all lines fit the 320 px width.
static void drawDrone(const id_data& u) {
  char line[40];
  char mac[18];
  int y = 28;

  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.print("DRONE ID");
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);

  formatMac(mac, sizeof(mac), u.mac);
  snprintf(line, sizeof(line), "MAC %s", mac);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "RSSI %d dBm %s", u.rssi, bandName(u.band));
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "ID %s", u.uav_id);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "LAT %.6f", u.lat_d);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "LON %.6f", u.long_d);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "ALT %d m  H %d m", u.altitude_msl, u.height_agl);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "SPD %d  HDG %d", u.speed, u.heading);
  tft.setCursor(4, y); tft.print(line); y += 20;

  snprintf(line, sizeof(line), "PLT %.4f %.4f", u.base_lat_d, u.base_long_d);
  tft.setCursor(4, y); tft.print(line);
}

// Heartbeat screen (DISPLAY_HEARTBEAT): drone in range + MAC + link OK.
static void drawHeartbeat(void) {
  char line[40];
  char mac[18];

  tft.fillScreen(ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.print("DRONE IN RANGE");
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  if (s_haveLastUav) {
    formatMac(mac, sizeof(mac), s_lastUav.mac);
    snprintf(line, sizeof(line), "MAC %s", mac);
    tft.setCursor(4, 28);
    tft.print(line);
  }
  tft.setCursor(4, 52);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.print("LINK OK");
}

// --- public API --------------------------------------------------------------

bool displayInit(void) {
  // Backlight first (IO45 active-high) via LEDC PWM: config.json
  // "lcd_backlight" (0-100, default 100) sets the duty; 0 = fully off
  // (panel powered, scanning continues). configLoad() runs before
  // displayInit() in setup(), so the value is ready here. A lit blank
  // panel localises a failed init to the SPI/panel side. (IO45 strapping -
  // VDD_SDIO - was sampled at reset; driving it here is safe.)
  uint8_t blPct = configGet()->lcd_backlight;
  if (ledcAttach(LCD_BL_PIN, LCD_BL_PWM_FREQ_HZ, LCD_BL_PWM_RES_BITS)) {
    ledcWrite(LCD_BL_PIN,
              (uint32_t)blPct * ((1u << LCD_BL_PWM_RES_BITS) - 1u) / 100u);
  } else {
    // PWM unavailable: plain GPIO full-on - never leave the panel dark.
    pinMode(LCD_BL_PIN, OUTPUT);
    digitalWrite(LCD_BL_PIN, HIGH);
  }

  // Custom SPI pins. These coincide with the esp32s3 variant defaults
  // (SCK=12, MOSI=11, MISO=13), but we begin explicitly so the routing does
  // not depend on the variant. CS (IO10) is driven by the library. The later
  // begin() inside the driver is a no-op: SPIClass::begin() returns early
  // once the bus is up.
  if (!SPI.begin(LCD_SCLK_PIN, LCD_MISO_PIN, LCD_MOSI_PIN)) {
    Serial.println("LCD init failed: SPI bus start");
    return false;
  }

  // tft.begin() is void in this library version - the SPI bus start above is
  // the only failure we can detect. rst = -1 -> driver sends ILI9341 SWRESET.
  tft.begin();
  // This ILI9341V module shows complementary colors with the library's
  // default (inversion off) - hardware-verified 2026-12-13: drawn red/green/
  // blue fills appeared cyan/magenta/yellow and the cyan title appeared red.
  // INVSON (cmd 0x21) restores true colors.
  tft.invertDisplay(true);
  tft.setRotation(1);  // 320x240 landscape; rotation 1 vs 3: hardware check
  drawSplash();

  s_displayOk = true;
  return true;
}

void displayShowState(display_state_t state, const id_data* uav) {
  if (!s_displayOk) {
    return;  // init failed (or never ran): stay dark, scanning continues
  }

  if (state == DISPLAY_DRONE && uav != NULL) {
    s_lastUav = *uav;  // copy by value; id_data is small (~100 B)
    s_haveLastUav = true;
  }

  // Redraw only on state change - the 5 s heartbeat blip would otherwise
  // flicker an identical screen. DISPLAY_DRONE always redraws: the data may
  // have changed (new decode) while the state did not.
  if (state == s_currentState && state != DISPLAY_DRONE) {
    return;
  }
  s_currentState = state;

  switch (state) {
    case DISPLAY_NO_DRONE:
      drawScanning();
      break;
    case DISPLAY_DRONE:
      if (uav != NULL) {
        drawDrone(*uav);
      } else if (s_haveLastUav) {
        drawDrone(s_lastUav);  // defensive: last-seen copy
      }
      break;
    case DISPLAY_HEARTBEAT:
      drawHeartbeat();
      break;
  }
}

#else  // !BOARD_HAS_LCD - XIAO envs: no panel. Call sites are capability-
        // gated, so these stubs are never referenced and are garbage-
        // collected from the link (footprint-identical builds).

bool displayInit(void) { return false; }

void displayShowState(display_state_t state, const id_data* uav) {
  (void)state;
  (void)uav;
}

#endif  // BOARD_HAS_LCD