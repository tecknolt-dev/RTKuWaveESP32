/*
  UM982 Dual-Antenna GNSS Heading Display - Round TFT
  MOZIHAO ESP32-S3 + UM982 "RTK_EVB" combo board
  ====================================================

  Reads NMEA position ($--GGA) and Unicore dual-antenna heading data from
  a Unicorecomm UM982 RTK/heading GNSS module, and shows live heading,
  compass direction, solution status, satellite count and an 8-character
  Maidenhead grid locator on a 360x360 round SPI TFT (GC9B72 driver).
  Also hosts a WiFi access point serving a live-updating status web page
  at http://192.168.4.1.

  HARDWARE
  --------
  Board: MOZIHAO ESP32-S3+UM982 combo board (silkscreen "RTK_EVB") -
  ESP32-S3-WROOM-1-N16R8 (16MB flash / 8MB PSRAM) and a UM982 module on
  one PCB, dual SMA antenna inputs with onboard bias-tees, two
  independent USB Type-C ports, TF/SD card slot. See the manufacturer's
  manual/schematic (Mozihao_UM982_ESP32_S3.pdf, included in this repo)
  for full pinout details.

  Fixed on the PCB (no wiring required):
    - UM982 Serial Port 1 <-> ESP32-S3 GPIO1 (RX) / GPIO2 (TX) - this is
      GPS_COM_PORT_NAME "com1" below.
    - UM982 Serial Port 2 -> its own independent Type-C (CH340N), for
      standalone module debugging with a terminal, bypassing the ESP32
      entirely.
    - UM982 Serial Port 3 on a GH1.25-6P connector (5V, GND, TXD3, RXD3,
      EVENT, 1PPS) - unused by this sketch.
    - SD/TF card on GPIO4 (MISO) / GPIO5 (MOSI) / GPIO6 (SCK) / GPIO7
      (CS) - reserved, unused by this sketch.
    - Each SMA antenna port has its own onboard 3.3V bias-tee - powered
      antennas connect directly, no external bias injector needed.
  GPIO8-21 is the documented-safe range for user peripherals on this
  module (clear of the SD card, the fixed GPS link, the boot-strap pins
  0/3/45/46, and the N16R8's internal octal-SPI PSRAM pins).

  Display wiring (6 signals - TE and SDO/MISO unused, write-only panel):
    SCL          -> GPIO12
    SDA (MOSI)   -> GPIO11
    CS           -> GPIO10
    DC           -> GPIO9
    RST          -> GPIO8
    BL           -> GPIO13   (backlight, driven HIGH, no PWM)
    VCC -> board 3.3V, GND -> board GND

  REQUIRED ONE-TIME RECEIVER CONFIG
  ----------------------------------
  Dual-antenna heading computation is NOT enabled by default on every
  UM982 unit. Before first use, connect a terminal to the UM982's own
  Serial Port 2 debug Type-C at 115200 baud and send:
    CONFIG SIGNALGROUP 3 6
    CONFIG HEADING VARIABLELENGTH
    SAVECONFIG
  SAVECONFIG persists this in the receiver's own flash, so it only
  needs doing once per unit.

  Known firmware quirk: some UM982 units reject the log name
  "UNIHEADINGA" outright (grammar error over the wire) and only accept
  "HEADINGA" instead - the two names are otherwise identical,
  field-for-field. This sketch requests both log names at boot and
  accepts either on the way in, so it works unmodified regardless of
  which log name your unit's firmware uses.

  LIBRARIES
  ---------
  - "GFX Library for Arduino" (moononournation) - Arduino Library Manager
  - Arduino_GC9B72 (MaliosDark, MIT licensed) - not in the Library
    Manager index, install as a ZIP library:
    https://github.com/MaliosDark/Arduino_GC9B72
    (the GC9B72 has no official vendor Arduino library). If the display
    looks garbled, inverted or mirrored, try a different rotation value
    in the Arduino_GC9B72 constructor below before suspecting the wiring.
  - WiFi / WebServer - bundled with the ESP32 Arduino core

  WEB PAGE
  --------
  webpage.h must stay alongside this .ino - it defines WEBPAGE_HTML, the
  page served at "/" with live JSON polled from "/data" once a second.

  CONFIGURABLE
  ------------
  HEADING_OFFSET_DEG - set this if your two antennas aren't mounted
  fore/aft on the structure's true heading axis (e.g. -90/0/+90 for a
  90-degree offset mount). Applied at parse time, so both the display
  and the web JSON show the already-corrected heading.
*/

#include <Arduino_GFX_Library.h>
#include <Arduino_GC9B72.h>   // not pulled in by the umbrella header on some
                              // installs - needed explicitly to compile
#include <WiFi.h>
#include <WebServer.h>
#include "webpage.h"   // defines WEBPAGE_HTML - keep this file alongside the .ino

// ---------- User-configurable settings ----------
#define GPS_BAUD        115200    // confirmed - same module, and matches this
                                   // board's own manual (default UM982 baud)
#define GPS_RXD2_PIN    1         // FIXED on this board - UM982 TXD1, not user wiring
#define GPS_TXD2_PIN    2         // FIXED on this board - UM982 RXD1, not user wiring
#define GPS_SERIAL      Serial2
#define GPS_COM_PORT_NAME "com1"  // confirmed: UM982 Serial Port 1 per this board's manual
                                   // (command string itself still just best-effort - see
                                   // header note above)

#define TFT_SCLK  12
#define TFT_MOSI  11
#define TFT_CS    10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_BL    13
#define TFT_ROTATION 0   // try 0-3 if the first boot looks upside-down/mirrored

#define DISPLAY_UPDATE_MS   500
#define DATA_TIMEOUT_MS     3000

// Heading mounting-offset correction (merged back in Dec 2026). This
// unit's two GPS antennas are mounted 90 deg off the structure's true
// forward-heading axis (ant.1 @ 270 deg, ant.2 @ 90 deg) rather than
// fore/aft. Configure as needed: -90, 0, +90, or any other correction
// value for your mounting. Added to the raw UNIHEADINGA heading at parse
// time (see handleUniHeadingA() below), then wrapped to 0-359.99, so
// every downstream consumer (display + web JSON) sees the corrected
// value.
#define HEADING_OFFSET_DEG -90.0

double normalizeHeading(double deg) {
  double d = fmod(deg, 360.0);
  if (d < 0) d += 360.0;
  return d;
}

// ESP32's own WiFi radio - a self-hosted access point. Distinct SSID so
// this can run alongside the original (loose-wire) round build and the
// e-paper unit without colliding. ESP32 defaults to 192.168.4.1.
#define AP_SSID       "GNSS-Heading-RoundV2"
#define AP_PASSWORD   "rtkrover1"   // WPA2 needs >=8 chars; use "" for an open network

Arduino_DataBus *gfxBus = new Arduino_ESP32SPI(TFT_DC, TFT_CS, TFT_SCLK, TFT_MOSI, GFX_NOT_DEFINED);
Arduino_GC9B72 *gfx = new Arduino_GC9B72(gfxBus, TFT_RST, TFT_ROTATION, false, 360, 360);

// Arduino_GFX doesn't define bare WHITE/BLACK/etc like Adafruit_GFX does -
// its color constants are prefixed RGB565_xxx.
#define COLOR_BG     RGB565_BLACK
#define COLOR_FG     RGB565_WHITE
#define COLOR_WARN   RGB565_YELLOW
#define COLOR_BAD    RGB565_RED

// ---------- Serial capture: NMEA ('$'...) and Unicore ASCII ('#'...) ----------
#define LINE_MAX_LEN 300
char lineBuf[LINE_MAX_LEN];
uint8_t lineIdx = 0;
bool lineCapturing = false;
char lineStartChar = 0;

// ---------- Diagnostics (Dec 18 2026) - see header note above ----------
unsigned long rawHashLineCount = 0;     // ANY line starting with '#', however malformed
unsigned long hashLineCount = 0;        // '#' lines that parsed far enough to get a log name
unsigned long dollarGgaCount = 0;       // total valid $..GGA sentences parsed
unsigned long uniHeadingMatchCount = 0; // of the above, how many were UNIHEADINGA
unsigned long lineOverflowCount = 0;
bool lineOverflowWarned = false;
unsigned long lastDiagPrintMs = 0;
uint8_t unmatchedNamesPrinted = 0;      // print only the first few, not a flood

// ---------- Latest heading solution (from #UNIHEADINGA) ----------
struct HeadingInfo {
  bool valid = false;
  char solStatus[24] = "NO DATA";
  double headingDeg = 0.0;
  double pitchDeg = 0.0;
  double baselineM = 0.0;
  double stdDevDeg = 0.0;
  uint8_t svUsed = 0;
  unsigned long lastUpdateMs = 0;
};

// ---------- Latest position solution (from $--GGA) ----------
// Lat/lon are parsed (needed to compute the grid locator below) but,
// per scope, are not themselves displayed - only the grid string is.
struct PosInfo {
  bool valid = false;
  uint8_t fixQuality = 0;
  uint8_t numSV = 0;
  double lat = 0.0;
  double lon = 0.0;
  char grid[10] = "";
  unsigned long lastUpdateMs = 0;
};

HeadingInfo heading;
PosInfo pos;
unsigned long lastDisplayMs = 0;
bool crcWarningPrinted = false;
bool screenInitialised = false;

const char* solStatusLabel(const char *status, bool haveData) {
  if (!haveData) return "NO DATA";
  if (strcmp(status, "SOL_COMPUTED") == 0) return "OK";
  if (strcmp(status, "INSUFFICIENT_OBS") == 0) return "NO OBS";
  if (strcmp(status, "COLD_START") == 0) return "COLD START";
  if (strcmp(status, "NO_CONVERGENCE") == 0) return "CONVERGING";
  return status;
}

// 8-character Maidenhead grid locator - identical routine to the other
// sketches, verified there against the (0,0 -> "JJ00aa00") reference.
void toMaidenhead(double lat, double lon, char *out) {
  lon += 180.0;
  lat += 90.0;

  int lonField = (int)(lon / 20.0);
  int latField = (int)(lat / 10.0);
  if (lonField > 17) lonField = 17;
  if (lonField < 0) lonField = 0;
  if (latField > 17) latField = 17;
  if (latField < 0) latField = 0;

  double lonRem = lon - lonField * 20.0;
  double latRem = lat - latField * 10.0;

  int lonSquare = (int)(lonRem / 2.0);
  int latSquare = (int)(latRem / 1.0);

  lonRem -= lonSquare * 2.0;
  latRem -= latSquare * 1.0;

  int lonSub = (int)(lonRem / (2.0 / 24.0));
  int latSub = (int)(latRem / (1.0 / 24.0));
  if (lonSub > 23) lonSub = 23;
  if (latSub > 23) latSub = 23;

  lonRem -= lonSub * (2.0 / 24.0);
  latRem -= latSub * (1.0 / 24.0);

  int lonExt = (int)(lonRem / ((2.0 / 24.0) / 10.0));
  int latExt = (int)(latRem / ((1.0 / 24.0) / 10.0));
  if (lonExt > 9) lonExt = 9;
  if (lonExt < 0) lonExt = 0;
  if (latExt > 9) latExt = 9;
  if (latExt < 0) latExt = 0;

  out[0] = 'A' + lonField;
  out[1] = 'A' + latField;
  out[2] = '0' + lonSquare;
  out[3] = '0' + latSquare;
  out[4] = 'a' + lonSub;
  out[5] = 'a' + latSub;
  out[6] = '0' + lonExt;
  out[7] = '0' + latExt;
  out[8] = '\0';
}

const char* compassPoint(double bearingDeg) {
  static const char* points[] = {
    "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
    "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"
  };
  int idx = (int)((bearingDeg + 11.25) / 22.5) % 16;
  return points[idx];
}

const char* fixQualityLabel(uint8_t q) {
  switch (q) {
    case 1: return "GPS";
    case 2: return "DGPS";
    case 4: return "RTK FIXED";
    case 5: return "RTK FLOAT";
    case 6: return "ESTIMATED";
    default: return "NO FIX";
  }
}

// ---------- WiFi web page (same idea as the e-paper unit's) ----------

WebServer server(80);

void handleRoot() {
  server.send_P(200, "text/html", WEBPAGE_HTML);
}

void handleData() {
  unsigned long hAge = millis() - heading.lastUpdateMs;
  bool hStale = (heading.lastUpdateMs == 0) || (hAge > DATA_TIMEOUT_MS);
  bool hReportValid = heading.valid && !hStale;

  unsigned long pAge = millis() - pos.lastUpdateMs;
  bool pStale = (pos.lastUpdateMs == 0) || (pAge > DATA_TIMEOUT_MS);
  bool pReportValid = pos.valid && !pStale;

  String json = "{";
  json += "\"headingValid\":"; json += (hReportValid ? "true" : "false"); json += ",";
  json += "\"headingMode\":\""; json += solStatusLabel(heading.solStatus, heading.lastUpdateMs != 0); json += "\",";
  json += "\"headingDeg\":"; json += String(heading.headingDeg, 2); json += ",";
  json += "\"headingOffsetDeg\":"; json += String(HEADING_OFFSET_DEG, 1); json += ",";
  json += "\"compass\":\""; json += compassPoint(heading.headingDeg); json += "\",";
  json += "\"headingAgeMs\":"; json += String(heading.lastUpdateMs == 0 ? -1 : (long)hAge); json += ",";
  json += "\"pitchDeg\":"; json += String(heading.pitchDeg, 2); json += ",";
  json += "\"baselineM\":"; json += String(heading.baselineM, 3); json += ",";
  json += "\"svUsed\":"; json += String(heading.svUsed); json += ",";

  json += "\"posValid\":"; json += (pReportValid ? "true" : "false"); json += ",";
  json += "\"fixQuality\":\""; json += fixQualityLabel(pos.fixQuality); json += "\",";
  json += "\"lat\":"; json += String(pos.lat, 7); json += ",";
  json += "\"lon\":"; json += String(pos.lon, 7); json += ",";
  json += "\"numSV\":"; json += String(pos.numSV); json += ",";
  json += "\"grid\":\""; json += pos.grid; json += "\"";
  json += "}";

  server.send(200, "application/json", json);
}

// ---------- Shared parsing helpers (unchanged from the other sketches) ----------

int splitFields(char *s, char *fields[], int maxFields) {
  int count = 0;
  char *p = s;
  fields[count++] = p;
  while (*p && count < maxFields) {
    if (*p == ',') {
      *p = '\0';
      fields[count++] = p + 1;
    }
    p++;
  }
  return count;
}

double nmeaToDecimalDegrees(double raw) {
  double deg = floor(raw / 100.0);
  double minutes = raw - deg * 100.0;
  return deg + minutes / 60.0;
}

void handleGga(char *fields[], int n) {
  if (n < 7) return;

  uint8_t fixQuality = (uint8_t)atoi(fields[6]);
  uint8_t numSV = (n >= 8) ? (uint8_t)atoi(fields[7]) : 0;

  pos.fixQuality = fixQuality;
  pos.numSV = numSV;
  pos.valid = (fixQuality >= 1);

  if (strlen(fields[2]) > 0 && strlen(fields[4]) > 0) {
    double lat = nmeaToDecimalDegrees(atof(fields[2]));
    double lon = nmeaToDecimalDegrees(atof(fields[4]));
    if (fields[3][0] == 'S') lat = -lat;
    if (fields[5][0] == 'W') lon = -lon;
    pos.lat = lat;
    pos.lon = lon;
    toMaidenhead(pos.lat, pos.lon, pos.grid);
  }

  pos.lastUpdateMs = millis();
}

void processNmeaSentence(char *s) {
  char *star = strchr(s, '*');
  if (!star) return;

  uint8_t expected = (uint8_t)strtol(star + 1, NULL, 16);
  uint8_t computed = 0;
  for (char *p = s; p < star; p++) {
    computed ^= (uint8_t)(*p);
  }
  if (computed != expected) return;

  *star = '\0';

  char *fields[20];
  int n = splitFields(s, fields, 20);
  if (n < 1) return;

  char *sentenceId = fields[0];
  size_t idLen = strlen(sentenceId);
  if (idLen < 3) return;
  const char *type = sentenceId + (idLen - 3);

  if (strcmp(type, "GGA") == 0) {
    dollarGgaCount++;
    handleGga(fields, n);
  }
}

uint32_t unicoreCrc32(const uint8_t *buf, size_t len) {
  uint32_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    uint32_t t = (crc ^ buf[i]) & 0xFF;
    for (int j = 0; j < 8; j++) {
      t = (t & 1) ? ((t >> 1) ^ 0xEDB88320UL) : (t >> 1);
    }
    crc = (crc >> 8) ^ t;
  }
  return crc;
}

void handleUniHeadingA(char *body) {
  char *fields[20];
  int n = splitFields(body, fields, 20);
  if (n < 8) return;

  strncpy(heading.solStatus, fields[0], sizeof(heading.solStatus) - 1);
  heading.solStatus[sizeof(heading.solStatus) - 1] = '\0';
  heading.valid = (strcmp(fields[0], "SOL_COMPUTED") == 0);

  heading.baselineM = atof(fields[2]);
  // Apply the mounting-offset correction here, at the point of parsing, so
  // every downstream consumer (display + web JSON) sees the corrected value.
  heading.headingDeg = normalizeHeading(atof(fields[3]) + HEADING_OFFSET_DEG);
  heading.pitchDeg = atof(fields[4]);
  heading.stdDevDeg = atof(fields[6]);
  if (n >= 11) heading.svUsed = (uint8_t)atoi(fields[10]);

  heading.lastUpdateMs = millis();
}

void processUnicoreLine(char *s) {
  char *star = strchr(s, '*');
  if (!star) return;

  uint32_t expected = (uint32_t)strtoul(star + 1, NULL, 16);
  uint32_t computed = unicoreCrc32((const uint8_t *)s, star - s);
  if (computed != expected && !crcWarningPrinted) {
    Serial.println("[unicore] CRC mismatch on a log line - parsing it anyway "
                    "(see protocol notes in the e-paper sketch's header). "
                    "Won't repeat this message.");
    crcWarningPrinted = true;
  }

  *star = '\0';

  char *semi = strchr(s, ';');
  if (!semi) return;
  *semi = '\0';
  char *header = s;
  char *body = semi + 1;

  char *nameEnd = strchr(header, ',');
  if (nameEnd) *nameEnd = '\0';
  const char *name = header;

  hashLineCount++;
  // Dec 18 2026: this board's UM982 firmware rejects "LOG COM1 UNIHEADINGA"
  // outright (GRAMMAR ERROR over the wire) and only knows the shorter
  // "HEADINGA" log name - a firmware-revision difference from the other
  // units in the fleet, which stream "#UNIHEADINGA" by that exact name.
  // Captured a real #HEADINGA line and its payload layout (SolStatus,
  // PosType,Length,Heading,Pitch,Reserved,HdgStdDev,PtchStdDev,StationID,
  // SVsTracked,SVsInSolution,...) matches UNIHEADINGA field-for-field, so
  // handleUniHeadingA() needs no index changes - just accept either name.
  if (strcmp(name, "UNIHEADINGA") == 0 || strcmp(name, "HEADINGA") == 0) {
    uniHeadingMatchCount++;
    handleUniHeadingA(body);
  } else if (unmatchedNamesPrinted < 5) {
    Serial.print("[diag] saw a '#' log that isn't UNIHEADINGA/HEADINGA: ");
    Serial.println(name);
    unmatchedNamesPrinted++;
  }
}

void handleSerialByte(char c) {
  if (c == '$' || c == '#') {
    lineCapturing = true;
    lineStartChar = c;
    lineIdx = 0;
    return;
  }
  if (!lineCapturing) return;

  if (c == '\r' || c == '\n') {
    if (lineIdx > 0) {
      lineBuf[lineIdx] = '\0';
      if (lineStartChar == '$') {
        processNmeaSentence(lineBuf);
      } else {
        rawHashLineCount++;
        processUnicoreLine(lineBuf);
      }
    }
    lineCapturing = false;
    lineIdx = 0;
    return;
  }

  if (lineIdx < LINE_MAX_LEN - 1) {
    lineBuf[lineIdx++] = c;
  } else {
    lineCapturing = false;
    lineIdx = 0;
    lineOverflowCount++;
    if (!lineOverflowWarned) {
      Serial.println("[diag] a serial line exceeded LINE_MAX_LEN and was dropped - "
                      "see lineOverflowCount in the periodic diagnostic print.");
      lineOverflowWarned = true;
    }
  }
}

void enableLog(const char *logName, const char *port, float periodSec) {
  GPS_SERIAL.print("log ");
  GPS_SERIAL.print(port);
  GPS_SERIAL.print(' ');
  GPS_SERIAL.print(logName);
  GPS_SERIAL.print(" ontime ");
  GPS_SERIAL.print(periodSec, 1);
  GPS_SERIAL.print("\r\n");
}

// ---------- Round display rendering ----------
// Fixed-width padded fields + setTextColor(fg, bg) so each redraw cleanly
// overwrites the previous value's character cells with no full-screen
// clear needed (avoids visible flicker on every update). Centring uses
// the default GFX font's 6x8 px-per-character-per-textSize cell.

void drawCentered(const char *text, int16_t textSize, int16_t yTop, uint16_t fg, uint16_t bg) {
  int16_t charW = 6 * textSize;
  int16_t charH = 8 * textSize;
  int16_t textW = charW * (int16_t)strlen(text);
  int16_t x = (360 - textW) / 2;
  (void)charH;
  gfx->setTextSize(textSize);
  gfx->setTextColor(fg, bg);
  gfx->setCursor(x, yTop);
  gfx->print(text);
}

void drawStaticLabels() {
  // Small static title near the top of the circle - drawn once, never
  // touched again by the per-field redraws below.
  drawCentered("HEADING", 2, 55, COLOR_FG, COLOR_BG);
}

void updateDisplay() {
  unsigned long now = millis();

  if (!screenInitialised) {
    gfx->fillScreen(COLOR_BG);
    drawStaticLabels();
    screenInitialised = true;
  }

  unsigned long hAge = now - heading.lastUpdateMs;
  bool hStale = (heading.lastUpdateMs == 0) || (hAge > DATA_TIMEOUT_MS);

  char headingStr[8];
  char compassStr[4];
  uint16_t headingColor = COLOR_FG;

  if (heading.lastUpdateMs == 0) {
    snprintf(headingStr, sizeof(headingStr), "------");
    snprintf(compassStr, sizeof(compassStr), "   ");
    headingColor = COLOR_WARN;
  } else {
    snprintf(headingStr, sizeof(headingStr), "%6.2f", heading.headingDeg);
    if (hStale || !heading.valid) {
      snprintf(compassStr, sizeof(compassStr), "   ");
      headingColor = hStale ? COLOR_BAD : COLOR_WARN;
    } else {
      snprintf(compassStr, sizeof(compassStr), "%-3s", compassPoint(heading.headingDeg));
    }
  }

  char statusStr[12];
  snprintf(statusStr, sizeof(statusStr), "%-11s",
           solStatusLabel(heading.solStatus, heading.lastUpdateMs != 0));

  char gridStr[9];
  snprintf(gridStr, sizeof(gridStr), "%-8s", pos.lastUpdateMs == 0 ? "" : pos.grid);

  char svStr[9];
  if (pos.lastUpdateMs == 0) {
    snprintf(svStr, sizeof(svStr), "SATS:--");
  } else {
    snprintf(svStr, sizeof(svStr), "SATS:%2u", pos.numSV);
  }

  drawCentered(headingStr, 6, 110, headingColor, COLOR_BG);
  drawCentered(compassStr, 4, 185, COLOR_FG, COLOR_BG);
  drawCentered(statusStr, 2, 235, COLOR_FG, COLOR_BG);
  drawCentered(gridStr, 2, 270, COLOR_FG, COLOR_BG);
  drawCentered(svStr, 2, 300, COLOR_FG, COLOR_BG);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("[boot] serial up");

  // WiFi/web server FIRST, before anything that can block (GPS init,
  // display init) - same lesson learned on the e-paper unit. That way
  // the AP is on the air even if a later step hangs.
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[boot] AP \"");
  Serial.print(AP_SSID);
  Serial.print("\" up, browse to http://");
  Serial.println(WiFi.softAPIP()); // normally 192.168.4.1

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  Serial.println("[boot] web server started");

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  gfx->begin();
  gfx->fillScreen(COLOR_BG);
  Serial.println("[boot] round display started");

  GPS_SERIAL.begin(GPS_BAUD, SERIAL_8N1, GPS_RXD2_PIN, GPS_TXD2_PIN);
  Serial.println("[boot] GPS UART started (fixed GPIO1/GPIO2 link to UM982 Serial Port 1)");

  enableLog("gpgga", GPS_COM_PORT_NAME, 1.0);

  // Dec 18 2026: request BOTH heading log names at boot. This unit's UM982
  // firmware only accepts "headinga" (confirmed - "uniheadinga" gets a
  // GRAMMAR ERROR response back), while other units in the fleet stream
  // "uniheadinga" under that exact name instead. Whichever name isn't valid
  // on a given unit is harmlessly rejected (the error response comes back
  // as a '$command,...' line, parsed and silently dropped by the ordinary
  // NMEA path); the other one takes. That keeps this one .ino working
  // unmodified across units with either firmware revision - and
  // processUnicoreLine() below now matches either log name on the way in.
  // NOTE: this LOG request only controls whether the log streams on this
  // port - the dual-antenna heading engine itself still has to be turned on
  // once, receiver-side, via a terminal: CONFIG SIGNALGROUP 3 6, CONFIG
  // HEADING VARIABLELENGTH, then SAVECONFIG so it persists across power
  // cycles (unlike the gpgsvh fix below, SAVECONFIG actually sticks here).
  enableLog("headinga", GPS_COM_PORT_NAME, 0.2);
  enableLog("uniheadinga", GPS_COM_PORT_NAME, 0.2);

  // Vendor-supplied fix (Dec 18 2026): without this, this specific unit
  // doesn't populate satellite tracking/constellation data (GSVH logs,
  // GPS/GLONASS/Galileo/BeiDou/QZSS) after a fresh power-up - it does NOT
  // persist across power cycles on its own (SAVECONFIG wasn't part of the
  // vendor's instruction), so it has to be re-sent every boot. This is a
  // raw global command, not our usual LOG/<port>/ONTIME convention -
  // reproduced exactly as the vendor gave it rather than guessed at.
  GPS_SERIAL.print("gpgsvh 1\r\n");

  Serial.println("[boot] setup complete - waiting for $..GGA / #UNIHEADINGA...");
}

void loop() {
  server.handleClient();

  while (GPS_SERIAL.available()) {
    handleSerialByte((char)GPS_SERIAL.read());
  }

  unsigned long now = millis();
  if (now - lastDisplayMs >= DISPLAY_UPDATE_MS) {
    lastDisplayMs = now;
    updateDisplay();
  }

  // Diagnostics (Dec 18 2026) - see header note. Remove once heading data
  // is confirmed flowing normally.
  if (now - lastDiagPrintMs >= 5000) {
    lastDiagPrintMs = now;
    Serial.print("[diag] # lines (raw/named): ");
    Serial.print(rawHashLineCount);
    Serial.print("/");
    Serial.print(hashLineCount);
    Serial.print("  UNIHEADINGA matched: ");
    Serial.print(uniHeadingMatchCount);
    Serial.print("  $..GGA parsed: ");
    Serial.print(dollarGgaCount);
    Serial.print("  line overflows: ");
    Serial.println(lineOverflowCount);
  }
}
