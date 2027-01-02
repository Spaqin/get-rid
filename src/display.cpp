// LCD display layer: text renderer + GUI renderer (displaytype
// "gui": SD BMP logo left, data fields right; generic quadcopter icon
// fallback - no external asset required).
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
#include "config.h"  // configGet(): lcd_backlight (0-100) + display_type + dronetype[]
#include <SD_MMC.h>  // BMP logo files live on the SD card (same API as config.cpp)
#include "sd_card.h" // sdMounted(): boot-mount result for the SD-missing warning (F8)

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

// SD-missing boot warning: one line on the scanning screens of both
// renderers, logging is disabled for the session.
// Red "SD CARD MISSING".
static void drawSdMissingWarning(int16_t x, int16_t y) {
#if defined(BOARD_HAS_SD)
  if (!sdMounted()) {
    tft.setTextSize(2);
    tft.setTextColor(ILI9341_RED, ILI9341_BLACK);
    tft.setCursor(x, y);
    tft.print("SD CARD MISSING");
  }
#endif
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
  drawSdMissingWarning(4, 76);  // F8: boot without card -> logging disabled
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
  drawSdMissingWarning(4, 76);  // F8: card missing -> logging disabled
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

// --- GUI renderer -----------------------------------------------------------

// Layout (320x240 landscape, rotation 1): left = logo area (110x110,
// vertically centred), right = fixed setCursor text lines. At text size 2
// (12x16 px/char) the right panel (x=120..319) fits 16 chars per line; every
// line is snprintf-truncated to fit.
#define GUI_LOGO_W    110
#define GUI_LOGO_H    110
#define GUI_LOGO_X    4                          // small left margin
#define GUI_LOGO_Y    ((240 - GUI_LOGO_H) / 2)   // = 65, vertically centred
#define GUI_TEXT_X    120                        // right panel left edge
#define GUI_BAND_ROWS 32                         // blit chunk height

// Generic quadcopter icon - GFX primitives only, no external asset: body +
// 4 rotor circles + arms, fitted into the given rect.
// Used whenever no logo is available (missing/corrupt/
// non-24-bit BMP, no dronetype match).
static void displayDrawGenericQuad(int16_t x, int16_t y, int16_t w, int16_t h) {
  const int cx = x + w / 2;
  const int cy = y + h / 2;
  const int off = (w < h ? w : h) / 3;  // rotor centre offset from centre
  const int r = off / 3;                // rotor radius
  // Arms first (under rotors and body).
  tft.drawLine(cx - off / 4, cy - off / 7, cx - off + r, cy - off + r, ILI9341_WHITE);
  tft.drawLine(cx + off / 4, cy - off / 7, cx + off - r, cy - off + r, ILI9341_WHITE);
  tft.drawLine(cx - off / 4, cy + off / 7, cx - off + r, cy + off - r, ILI9341_WHITE);
  tft.drawLine(cx + off / 4, cy + off / 7, cx + off - r, cy + off - r, ILI9341_WHITE);
  // Rotors.
  tft.drawCircle(cx - off, cy - off, r, ILI9341_CYAN);
  tft.drawCircle(cx + off, cy - off, r, ILI9341_CYAN);
  tft.drawCircle(cx - off, cy + off, r, ILI9341_CYAN);
  tft.drawCircle(cx + off, cy + off, r, ILI9341_CYAN);
  // Body.
  tft.fillRoundRect(cx - off / 3, cy - off / 5, (off * 2) / 3, (off * 2) / 5,
                    3, ILI9341_WHITE);
}

// Minimal 24-bit uncompressed BMP reader. Accepts 'BM' +
// BITMAPINFOHEADER (biSize >= 40), 24 bpp, BI_RGB (compression == 0),
// 1 plane; anything else -> false and the caller falls back to the generic
// icon (corrupt/missing/non-24-bit files must not crash or hang).
// Blit is band-by-band (<= GUI_BAND_ROWS rows) through
// drawRGBBitmap - the pinned Adafruit GFX 2.0.1 has no pushImage, and
// drawRGBBitmap is its RAM-resident equivalent (row-major RGB565,
// top-to-bottom). Clip+centre: a logo larger than the area is centre-cropped,
// a smaller one is centred on black.
// No full framebuffer and no persistent allocation: one transient heap
// buffer (~7.4 KB: band RGB565 + one BGR row scratch), freed before return -
// buzzerTask's stack is only 4096 B, so nothing large may live on the stack.
static bool displayLoadLogo(const char *sd_path) {
  if (sd_path == NULL || sd_path[0] == '\0') return false;
  File f = SD_MMC.open(sd_path, FILE_READ);
  if (!f) return false;

  bool ok = false;
  uint16_t *band = NULL;  // freed below on every path (do/while(0) + break)
  uint8_t  *row  = NULL;
  do {
    uint8_t hdr[54];
    if (f.read(hdr, sizeof(hdr)) != (int)sizeof(hdr)) break;
    if (hdr[0] != 'B' || hdr[1] != 'M') break;  // not a BMP

    uint32_t offBits = (uint32_t)hdr[10] | ((uint32_t)hdr[11] << 8) |
                       ((uint32_t)hdr[12] << 16) | ((uint32_t)hdr[13] << 24);
    uint32_t dibSize = (uint32_t)hdr[14] | ((uint32_t)hdr[15] << 8) |
                       ((uint32_t)hdr[16] << 16) | ((uint32_t)hdr[17] << 24);
    int32_t  w       = (int32_t)((uint32_t)hdr[18] | ((uint32_t)hdr[19] << 8) |
                       ((uint32_t)hdr[20] << 16) | ((uint32_t)hdr[21] << 24));
    int32_t  h       = (int32_t)((uint32_t)hdr[22] | ((uint32_t)hdr[23] << 8) |
                       ((uint32_t)hdr[24] << 16) | ((uint32_t)hdr[25] << 24));
    uint16_t planes  = (uint16_t)(hdr[26] | ((uint16_t)hdr[27] << 8));
    uint16_t bits    = (uint16_t)(hdr[28] | ((uint16_t)hdr[29] << 8));
    uint32_t comp    = (uint32_t)hdr[30] | ((uint32_t)hdr[31] << 8) |
                       ((uint32_t)hdr[32] << 16) | ((uint32_t)hdr[33] << 24);

    if (dibSize < 40 || planes != 1 || bits != 24 || comp != 0) break;
    if (w <= 0 || h == 0 || w > 4096 || h > 4096) break;  // sanity
    if (offBits < 54) break;  // 24-bit BMPs carry no palette; pixel data
                              // starts at or after the two headers

    bool   topDown = (h < 0);  // negative height = top-down row order
    uint32_t ih    = (uint32_t)(topDown ? -h : h);
    uint32_t stride = (((uint32_t)w * 3u) + 3u) / 4u * 4u;  // 4-byte aligned rows

    // Clip+centre into the logo area.
    uint32_t cropW = ((uint32_t)w < GUI_LOGO_W) ? (uint32_t)w : GUI_LOGO_W;
    uint32_t cropH = (ih < GUI_LOGO_H) ? ih : GUI_LOGO_H;
    uint32_t cropX = (((uint32_t)w) - cropW) / 2;
    uint32_t cropY = (ih - cropH) / 2;

    band = (uint16_t *)malloc(GUI_BAND_ROWS * cropW * sizeof(uint16_t));
    row  = (uint8_t  *)malloc(cropW * 3u);
    if (band == NULL || row == NULL) break;  // heap exhausted -> generic icon

    uint32_t y = 0;
    while (y < cropH) {
      uint32_t bandH = cropH - y;
      if (bandH > GUI_BAND_ROWS) bandH = GUI_BAND_ROWS;
      bool bandOk = true;
      for (uint32_t r = 0; r < bandH; r++) {
        // Image row cropY+y+r (top-down in image coords) -> file row. Bottom-up
        // BMPs store row 0 at the image bottom, so file row = ih-1-image row.
        uint32_t iy = cropY + y + r;
        uint32_t fy = topDown ? iy : (ih - 1u - iy);
        f.seek((size_t)(offBits + fy * stride + cropX * 3u));
        if (f.read(row, cropW * 3u) != (int)(cropW * 3u)) { bandOk = false; break; }
        // BGR -> RGB565 into the band buffer, row r (top-to-bottom).
        uint16_t *dst = band + (size_t)r * cropW;
        for (uint32_t i = 0; i < cropW; i++) {
          uint8_t b = row[i * 3u], g = row[i * 3u + 1u], rr = row[i * 3u + 2u];
          dst[i] = (uint16_t)(((rr & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
        }
      }
      if (!bandOk) break;  // short read: truncated/corrupt file -> fall back
      tft.drawRGBBitmap(GUI_LOGO_X, GUI_LOGO_Y + (int)y, band,
                        (int)cropW, (int)bandH);
      y += bandH;
    }
    ok = (y >= cropH);
  } while (0);

  free(band);
  free(row);
  f.close();
  return ok;
}

// Header line: "Get-RID" + state tag.
static void drawGuiHeader(const char *state) {
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.print("Get-RID");
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(" ");
  tft.print(state);
}

// "MFR <value>" / "MOD <value>" from the matched dronetype entry, else "--"
// (unmatched MAC or no entry). 11 value chars keeps label+value within the
// 16-char right-panel width at text size 2.
static void drawGuiMfrMod(const dronetype_t *dt) {
  char line[24];
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  if (dt != NULL && dt->manufacturer[0] != '\0') {
    snprintf(line, sizeof(line), "MFR %.11s", dt->manufacturer);
  } else {
    snprintf(line, sizeof(line), "MFR --");
  }
  tft.setCursor(GUI_TEXT_X, 28);
  tft.print(line);
  if (dt != NULL && dt->model[0] != '\0') {
    snprintf(line, sizeof(line), "MOD %.11s", dt->model);
  } else {
    snprintf(line, sizeof(line), "MOD --");
  }
  tft.setCursor(GUI_TEXT_X, 48);
  tft.print(line);
}

// Bottom strip: last-seen MAC, full width from x=4 (23 chars fit at size 2).
static void drawGuiLastSeen(void) {
  char line[24];
  char mac[18];
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_DARKGREY, ILI9341_BLACK);
  if (s_haveLastUav) {
    formatMac(mac, sizeof(mac), s_lastUav.mac);
    snprintf(line, sizeof(line), "Last: %s", mac);
  } else {
    snprintf(line, sizeof(line), "Last: --");
  }
  tft.setCursor(4, 200);
  tft.print(line);
}

// GUI drone screen: logo (SD BMP via dronetype.graphic, else generic icon)
// left; manufacturer/model + drone lat/lon/alt + pilot lat/lon right.
static void drawGuiDrone(const id_data &u) {
  char line[24];
  const dronetype_t *dt = configFindDronetype(u.mac);

  tft.fillScreen(ILI9341_BLACK);
  bool logoOk = false;
  if (dt != NULL && dt->graphic[0] != '\0') {
    logoOk = displayLoadLogo(dt->graphic);
    if (!logoOk) {
      // One console note, generic icon, no crash.
      Serial.printf("display: logo load failed (%s) - generic icon\n",
                    dt->graphic);
    }
  }
  if (!logoOk) {
    displayDrawGenericQuad(GUI_LOGO_X, GUI_LOGO_Y, GUI_LOGO_W, GUI_LOGO_H);
  }

  drawGuiHeader("DRONE");
  drawGuiMfrMod(dt);

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  int y = 72;
  snprintf(line, sizeof(line), "LAT %.6f", u.lat_d);
  tft.setCursor(GUI_TEXT_X, y); tft.print(line); y += 20;
  snprintf(line, sizeof(line), "LON %.6f", u.long_d);
  tft.setCursor(GUI_TEXT_X, y); tft.print(line); y += 20;
  snprintf(line, sizeof(line), "ALT %d m", u.altitude_msl);
  tft.setCursor(GUI_TEXT_X, y); tft.print(line); y += 24;
  snprintf(line, sizeof(line), "PLT %.6f", u.base_lat_d);
  tft.setCursor(GUI_TEXT_X, y); tft.print(line); y += 20;
  snprintf(line, sizeof(line), "PLN %.6f", u.base_long_d);
  tft.setCursor(GUI_TEXT_X, y); tft.print(line);

  drawGuiLastSeen();
}

// GUI heartbeat screen: generic icon + link OK + last-drone MFR/MOD.
static void drawGuiHeartbeat(void) {
  tft.fillScreen(ILI9341_BLACK);
  displayDrawGenericQuad(GUI_LOGO_X, GUI_LOGO_Y, GUI_LOGO_W, GUI_LOGO_H);
  drawGuiHeader("IN RANGE");

  const dronetype_t *dt =
      s_haveLastUav ? configFindDronetype(s_lastUav.mac) : NULL;
  drawGuiMfrMod(dt);

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.setCursor(GUI_TEXT_X, 72);
  tft.print("LINK OK");

  drawGuiLastSeen();
}

// GUI scanning screen: generic icon + status (parity with text mode).
static void drawGuiScanning(void) {
  tft.fillScreen(ILI9341_BLACK);
  displayDrawGenericQuad(GUI_LOGO_X, GUI_LOGO_Y, GUI_LOGO_W, GUI_LOGO_H);
  drawGuiHeader("SCANNING");
  drawGuiMfrMod(NULL);  // no detection to match -> "--" lines
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setCursor(GUI_TEXT_X, 72);
  tft.print("Scanning...");
  drawSdMissingWarning(GUI_TEXT_X, 96);  // F8: card missing -> logging disabled
  drawGuiLastSeen();
}

// --- Battery widget (F7) -----------------------------------------------------
//
// Top-right corner - free in both renderers (text title is top-left; the GUI
// header ends well before x=226 and the right panel starts at y=28). 60x10
// bar + 1 px border + "NNN%" at text size 1 to the left. Colors: green > 60 %,
// yellow 30-60 %, red < 30 %; no USB/blue branch (ruling 9.1 - the board has
// no USB-detect pin). Color steps carry +/-2 % hysteresis against the percent
// at the last switch, so ADC noise around a threshold cannot flicker the bar.
#if defined(BOARD_HAS_BATTERY_ADC)

#include "battery.h"  // batteryPercent()

#define BAT_BAR_W   60
#define BAT_BAR_H   10
#define BAT_BAR_X   (320 - BAT_BAR_W - 4)  // = 256: 4 px right margin
#define BAT_BAR_Y   4
#define BAT_TXT_X   (BAT_BAR_X - 4 - 24)   // = 228: 4 chars at size 1 (6 px each)
#define BAT_TXT_Y   (BAT_BAR_Y + 1)        // vertically centred on the bar

static uint8_t  s_batColorAnchorPct = 255;  // percent when the color was last set
static uint16_t s_batColor = ILI9341_GREEN;

// Self-contained redraw: clears the widget zone first (background is black
// on every screen), then border + proportional fill + percent text. The 60 s
// light refresh calls this without redrawing the screen.
static void drawBatteryWidget(void) {
  uint8_t pct = batteryPercent();

  uint16_t target = (pct > 60)  ? ILI9341_GREEN
                  : (pct >= 30) ? ILI9341_YELLOW
                                : ILI9341_RED;
  if (s_batColorAnchorPct == 255 ||
      (int)pct - (int)s_batColorAnchorPct >= 2 ||
      (int)s_batColorAnchorPct - (int)pct >= 2) {
    s_batColor = target;
    s_batColorAnchorPct = pct;
  }

  tft.fillRect(BAT_TXT_X - 2, BAT_BAR_Y - 1,
               (BAT_BAR_X + BAT_BAR_W + 2) - (BAT_TXT_X - 2),
               BAT_BAR_H + 2, ILI9341_BLACK);
  tft.drawRect(BAT_BAR_X, BAT_BAR_Y, BAT_BAR_W, BAT_BAR_H, ILI9341_WHITE);
  int fillW = (int)((uint32_t)(BAT_BAR_W - 2) * pct / 100u);  // inside the border
  if (fillW > 0) {
    tft.fillRect(BAT_BAR_X + 1, BAT_BAR_Y + 1, fillW, BAT_BAR_H - 2, s_batColor);
  }
  char line[8];
  snprintf(line, sizeof(line), "%3d%%", pct);
  tft.setTextSize(1);
  tft.setTextColor(s_batColor, ILI9341_BLACK);
  tft.setCursor(BAT_TXT_X, BAT_TXT_Y);
  tft.print(line);
}

#endif  // BOARD_HAS_BATTERY_ADC

// --- ELRS presence indicator --------------------------------------------
//
// Lower-right corner - free in both renderers: the text screens' lowest
// line ends at y=183 (drone screen) and the GUI renderer's lowest content is
// the last-seen strip at y=200..215 (x 4..280); the logo/right column sit
// well above. "FPV (ELRS)!" is 11 chars at text size 2 (12x16 px/char) =
// 132x16 px, right-aligned with 4 px margins; the 2 px-padded clear rect
// (rows 218..237) stays clear of the GUI last-seen line. Orange matches the
// ELRS LED alert amber (kAmber 255,160,0 in elrs_detect.cpp;
// ILI9341_ORANGE = 255,165,0).
#if defined(BOARD_HAS_ELRS_DETECT)

#include "elrs_detect.h"  // elrsDetectPresent()

#define ELRS_IND_W      (11 * 12)           // 11 chars x 12 px at size 2
#define ELRS_IND_H      16                  // glyph height at text size 2
#define ELRS_IND_X      (320 - 4 - ELRS_IND_W)  // = 184: 4 px right margin
#define ELRS_IND_Y      (240 - 4 - ELRS_IND_H)  // = 220: 4 px bottom margin

// Self-contained redraw: clears the indicator zone first (background is
// black on every screen), then the text only while a link is latched
// present. Widget-only - no full-screen redraw.
static void drawElrsIndicator(bool present) {
  tft.fillRect(ELRS_IND_X - 2, ELRS_IND_Y - 2,
               ELRS_IND_W + 4, ELRS_IND_H + 4, ILI9341_BLACK);
  if (!present) return;
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_ORANGE, ILI9341_BLACK);
  tft.setCursor(ELRS_IND_X, ELRS_IND_Y);
  tft.print("FPV (ELRS)!");
}

#endif  // BOARD_HAS_ELRS_DETECT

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
  // default (inversion off) - drawn red/green/
  // blue fills appeared cyan/magenta/yellow and the cyan title appeared red.
  // INVSON (cmd 0x21) restores true colors.
  tft.invertDisplay(true);
  tft.setRotation(1);  // 320x240 landscape; rotation 1 vs 3: hardware check
  // Boot screen follows displaytype: GUI mode shows
  // the GUI idle screen instead of the text splash - a text splash at boot
  // in GUI mode reads as "the GUI did not start". Text mode and XIAO boards
  // are unaffected (this block is BOARD_HAS_LCD-only; text path unchanged).
  if (strcmp(configGet()->display_type, "gui") == 0) {
    drawGuiScanning();
  } else {
    drawSplash();
  }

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

  // Renderer selection per config. Exact "gui" -> GUI renderer; any
  // other value ("text", unknown, absent) -> text renderer.
  // configGet() is a static pointer read - safe per call.
  const bool gui =
      (strcmp(configGet()->display_type, "gui") == 0);

  switch (state) {
    case DISPLAY_NO_DRONE:
      if (gui) drawGuiScanning(); else drawScanning();
      break;
    case DISPLAY_DRONE:
      if (uav != NULL) {
        if (gui) drawGuiDrone(*uav); else drawDrone(*uav);
      } else if (s_haveLastUav) {
        // defensive: last-seen copy
        if (gui) drawGuiDrone(s_lastUav); else drawDrone(s_lastUav);
      }
      break;
    case DISPLAY_HEARTBEAT:
      if (gui) drawGuiHeartbeat(); else drawHeartbeat();
      break;
  }

#if defined(BOARD_HAS_BATTERY_ADC)
  // Battery widget on top of every freshly drawn screen (all states, both
  // modes). The same-state early return above skips identical redraws; the
  // 60 s displayShowBattery() poll in loop() keeps the bar current between
  // state changes.
  drawBatteryWidget();
#endif

#if defined(BOARD_HAS_ELRS_DETECT)
  // ELRS presence indicator on top of every freshly drawn screen (all
  // states, both modes) - same gating as the battery widget above. The
  // same-state early return skips identical redraws; the change-triggered
  // displayShowElrs() poll in loop() keeps the corner current between state
  // changes.
  displayShowElrs(elrsDetectPresent());
#endif
}

// Battery widget refresh entry point (F7): widget-only redraw, no full
// screen - safe on a 60 s cadence from loop() without flicker. No-op when
// the panel init failed.
void displayShowBattery(void) {
  if (!s_displayOk) return;
#if defined(BOARD_HAS_BATTERY_ADC)
  drawBatteryWidget();
#endif
}

// ELRS presence indicator entry point: indicator-only redraw, no full
// screen - safe on presence changes from loop() without flicker. No-op when
// the panel init failed.
void displayShowElrs(bool present) {
  if (!s_displayOk) return;
#if defined(BOARD_HAS_ELRS_DETECT)
  drawElrsIndicator(present);
#endif
}

#else  // !BOARD_HAS_LCD - XIAO envs: no panel. Call sites are capability-
        // gated, so these stubs are never referenced and are garbage-
        // collected from the link (footprint-identical builds).

bool displayInit(void) { return false; }

void displayShowState(display_state_t state, const id_data* uav) {
  (void)state;
  (void)uav;
}

void displayShowBattery(void) {}

void displayShowElrs(bool present) { (void)present; }

#endif  // BOARD_HAS_LCD
