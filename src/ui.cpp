#include "ui.h"
#include "aircraft.h"
#include "net.h"
#include "settings.h"
#include "web.h"
#include <SPI.h>
#include <WiFi.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>

// ---------------------------------------------------------------------------
// Layout (landscape 320 x 240)
// ---------------------------------------------------------------------------
static const int SCR_W = 320, SCR_H = 240;
static const int RADAR = 240;                 // radar square, left side
static const int RCX = RADAR / 2, RCY = RADAR / 2, RR = RADAR / 2 - 4;
static const int PX = RADAR;                  // side panel x
static const int PW = SCR_W - RADAR;          // side panel width (80)
static const int BAR_Y = 214, BAR_H = SCR_H - BAR_Y;  // bottom button bar

// Colours
static const uint16_t C_BG = TFT_BLACK;
static const uint16_t C_PANEL = 0x0841;
static const uint16_t C_RING = 0x0200;        // dark green
static const uint16_t C_RING_TXT = 0x03E0;
static const uint16_t C_DIM = 0x7BEF;         // grey
static const uint16_t C_BTN = 0x18E3;
static const uint16_t C_BTN_EDGE = 0x3A0A;
static const uint16_t C_ACCENT = 0x07FF;      // cyan
static const uint16_t C_HOME = TFT_WHITE;

static TFT_eSPI tft;
static TFT_eSprite radar(&tft);
static bool spriteOk = false;
static SPIClass touchSpi(VSPI);
static XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

enum View { V_RADAR, V_LIST, V_DETAIL };
static View view = V_RADAR;
static bool viewDirty = true;     // full redraw needed
static AircraftList list;         // local copy of net data
static char selHex[7] = "";
static Aircraft selCopy;          // last known data of the selected aircraft
static bool selValid = false;
static int listScroll = 0;
static uint32_t infoUntil = 0;  // settings-address screen shown until then
static const int LIST_ROWS = 9;
static uint8_t zoomIdx = 0;
static uint8_t zoomCount = 0;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static uint16_t hsv565(float h, float s, float v) {
  float c = v * s, x = c * (1 - fabsf(fmodf(h / 60.0f, 2) - 1)), m = v - c;
  float r, g, b;
  if (h < 60) { r = c; g = x; b = 0; }
  else if (h < 120) { r = x; g = c; b = 0; }
  else if (h < 180) { r = 0; g = c; b = x; }
  else if (h < 240) { r = 0; g = x; b = c; }
  else if (h < 300) { r = x; g = 0; b = c; }
  else { r = c; g = 0; b = x; }
  return tft.color565((r + m) * 255, (g + m) * 255, (b + m) * 255);
}

// Altitude colour scale similar to tar1090: orange (low) -> green -> blue -> magenta (high)
static uint16_t altColor(const Aircraft& a) {
  if (a.onGround) return C_DIM;
  if (!a.hasAlt) return TFT_LIGHTGREY;
  float alt = a.altFt, h;
  if (alt <= 2000) h = 20;
  else if (alt <= 10000) h = 20 + (alt - 2000) / 8000.0f * 120;
  else if (alt <= 40000) h = 140 + (alt - 10000) / 30000.0f * 160;
  else h = 300;
  return hsv565(h, 0.85f, 1.0f);
}

static void fmtAlt(const Aircraft& a, char* buf, size_t len, bool commas = false) {
  if (a.onGround) snprintf(buf, len, "GND");
  else if (!a.hasAlt) snprintf(buf, len, "---");
  else if (commas && a.altFt >= 1000)
    snprintf(buf, len, "%ld,%03ld", (long)(a.altFt / 1000), (long)(abs(a.altFt) % 1000));
  else snprintf(buf, len, "%ld", (long)a.altFt);
}

static void fmtDist(float nm, char* buf, size_t len) {
  if (nm < 10) snprintf(buf, len, "%.1f", nm);
  else snprintf(buf, len, "%d", (int)roundf(nm));
}

// Position now, extrapolated from the last report.
static void currentPos(const Aircraft& a, float& lat, float& lon) {
  lat = a.lat;
  lon = a.lon;
  if (!DEAD_RECKONING || isnan(a.gs) || isnan(a.track) || a.onGround) return;
  float t = a.seenPos + (millis() - a.fetchedMs) / 1000.0f;
  if (t > MAX_EXTRAPOLATE_SEC) t = MAX_EXTRAPOLATE_SEC;
  geo::project(a.lat, a.lon, a.track, a.gs * t / 3600.0f, lat, lon);
}

static float rangeNm() { return ZOOM_LEVELS_NM[zoomIdx]; }

// Returns false if outside the radar circle.
static bool toScreen(float lat, float lon, int& x, int& y) {
  float dy = (lat - settings.lat) * 60.0f;
  float dx = (lon - settings.lon) * 60.0f * cosf(settings.lat * geo::DEG2RAD);
  float k = RR / rangeNm();
  x = RCX + (int)roundf(dx * k);
  y = RCY - (int)roundf(dy * k);
  float r2 = (dx * dx + dy * dy) * k * k;
  return r2 <= (float)(RR + 2) * (RR + 2);
}

static int findSelected() {
  for (int i = 0; i < list.count; i++)
    if (strcmp(list.ac[i].hex, selHex) == 0) return i;
  return -1;
}

static void select(const Aircraft& a) {
  strlcpy(selHex, a.hex, sizeof(selHex));
  selCopy = a;
  selValid = true;
  view = V_DETAIL;
  viewDirty = true;
}

static void setLed(bool r, bool g, bool b) {
  if (!LED_STATUS) return;
  digitalWrite(PIN_LED_R, !r);  // active low
  digitalWrite(PIN_LED_G, !g);
  digitalWrite(PIN_LED_B, !b);
}

static void setBacklight(uint8_t v) { ledcWrite(0, v); }

static void button(int x, int y, int w, int h, const char* label, uint16_t fg = TFT_WHITE) {
  tft.fillRoundRect(x + 1, y + 1, w - 2, h - 2, 5, C_BTN);
  tft.drawRoundRect(x + 1, y + 1, w - 2, h - 2, 5, C_BTN_EDGE);
  tft.setTextColor(fg, C_BTN);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(label, x + w / 2, y + h / 2 + 1, 2);
}

static bool inRect(int px, int py, int x, int y, int w, int h) {
  return px >= x && px < x + w && py >= y && py < y + h;
}

static void drawUpDown(int x, int y, int vr, uint16_t col) {
  if (vr > 300) tft.fillTriangle(x, y + 4, x + 6, y + 4, x + 3, y - 2, col);
  else if (vr < -300) tft.fillTriangle(x, y - 2, x + 6, y - 2, x + 3, y + 4, col);
}

static void statusText(char* buf, size_t len, uint16_t& col) {
  NetStatus st = netGetStatus();
  if (st.error[0]) {
    snprintf(buf, len, "%s", st.error);
    col = TFT_RED;
  } else if (st.lastOkMs == 0) {
    snprintf(buf, len, "Loading...");
    col = TFT_YELLOW;
  } else {
    snprintf(buf, len, "%lus ago", (millis() - st.lastOkMs) / 1000);
    col = C_DIM;
  }
  setLed(st.error[0] != 0, false, st.fetching);
}

// ---------------------------------------------------------------------------
// Radar view
// ---------------------------------------------------------------------------
static void drawPlaneIcon(TFT_eSprite& s, int x, int y, float trk, uint16_t col) {
  if (isnan(trk)) {
    s.fillRect(x - 2, y - 2, 5, 5, col);
    return;
  }
  float t = trk * geo::DEG2RAD;
  float sx = sinf(t), cy = -cosf(t);          // forward unit vector (screen)
  float px = -cy, py = sx;                    // perpendicular
  int nx = x + sx * 7, ny = y + cy * 7;       // nose
  int lx = x - sx * 4 + px * 4, ly = y - cy * 4 + py * 4;
  int rx = x - sx * 4 - px * 4, ry = y - cy * 4 - py * 4;
  s.fillTriangle(nx, ny, lx, ly, x - sx * 1.5f, y - cy * 1.5f, col);
  s.fillTriangle(nx, ny, rx, ry, x - sx * 1.5f, y - cy * 1.5f, col);
}

static void drawRadarSprite() {
  TFT_eSprite& s = radar;
  s.fillSprite(C_BG);

  // Range rings + crosshair
  for (int i = 1; i <= 3; i++) s.drawCircle(RCX, RCY, RR * i / 3, C_RING);
  s.drawFastHLine(RCX - RR, RCY, RR * 2, C_RING);
  s.drawFastVLine(RCX, RCY - RR, RR * 2, C_RING);
  s.setTextColor(C_RING_TXT);
  s.setTextDatum(TL_DATUM);
  char buf[16];
  for (int i = 1; i <= 3; i++) {
    float nm = rangeNm() * i / 3;
    if (nm < 10 && fmodf(nm, 1) > 0.05f) snprintf(buf, sizeof(buf), "%.1f", nm);
    else snprintf(buf, sizeof(buf), "%d", (int)roundf(nm));
    int r = RR * i / 3;
    s.drawString(buf, RCX + r * 0.707f + 2, RCY + r * 0.707f - 2, 1);
  }
  s.setTextColor(C_RING_TXT);
  s.setTextDatum(MC_DATUM);
  s.drawString("N", RCX, 6, 1);
  s.drawString("S", RCX, RADAR - 5, 1);
  s.drawString("E", RADAR - 5, RCY, 1);
  s.drawString("W", 5, RCY, 1);

  // Sweep
  if (RADAR_SWEEP) {
    float ang = (millis() % 4000) / 4000.0f * 360.0f;
    for (int i = 5; i >= 0; i--) {
      float a = (ang - i * 4) * geo::DEG2RAD;
      uint8_t g = i == 0 ? 255 : 110 - i * 18;
      s.drawLine(RCX, RCY, RCX + sinf(a) * RR, RCY - cosf(a) * RR, tft.color565(0, g, 0));
    }
  }

  // Aircraft
  int visible = 0;
  int sx[MAX_AIRCRAFT], sy[MAX_AIRCRAFT];
  bool on[MAX_AIRCRAFT];
  for (int i = 0; i < list.count; i++) {
    float lat, lon;
    currentPos(list.ac[i], lat, lon);
    on[i] = toScreen(lat, lon, sx[i], sy[i]);
    if (on[i]) visible++;
  }
  bool labels = visible <= 25;
  bool blink = (millis() / 400) & 1;

  // Draw far-to-near so the closest planes are on top.
  for (int i = list.count - 1; i >= 0; i--) {
    if (!on[i]) continue;
    const Aircraft& a = list.ac[i];
    uint16_t col = altColor(a);
    int x = sx[i], y = sy[i];

    // 1-minute speed vector
    if (!isnan(a.gs) && !isnan(a.track) && !a.onGround) {
      float len = (a.gs / 60.0f) * RR / rangeNm();
      if (len > 2) {
        float t = a.track * geo::DEG2RAD;
        s.drawLine(x, y, x + sinf(t) * len, y - cosf(t) * len, C_DIM);
      }
    }
    drawPlaneIcon(s, x, y, a.track, col);

    if (a.emergency && blink) s.drawCircle(x, y, 11, TFT_RED);
    if (selValid && strcmp(a.hex, selHex) == 0) s.drawCircle(x, y, 10, TFT_WHITE);

    if (labels) {
      s.setTextDatum(TL_DATUM);
      s.setTextColor(col);
      s.drawString(a.label(), x + 8, y - 8, 1);
      if (a.hasAlt) {
        snprintf(buf, sizeof(buf), "%ld", (long)((a.altFt + 50) / 100));  // flight level style
        s.setTextColor(C_DIM);
        s.drawString(buf, x + 8, y + 1, 1);
      }
    }
  }

  // Home marker
  s.drawFastHLine(RCX - 4, RCY, 9, C_HOME);
  s.drawFastVLine(RCX, RCY - 4, 9, C_HOME);
  s.drawCircle(RCX, RCY, 2, C_HOME);

  radar.pushSprite(0, 0);
}

static void drawRadarFallback() {
  // Without a sprite (low memory) redraw directly; flickers a bit.
  tft.fillRect(0, 0, RADAR, RADAR, C_BG);
  for (int i = 1; i <= 3; i++) tft.drawCircle(RCX, RCY, RR * i / 3, C_RING);
  for (int i = 0; i < list.count; i++) {
    float lat, lon;
    int x, y;
    currentPos(list.ac[i], lat, lon);
    if (!toScreen(lat, lon, x, y)) continue;
    tft.fillCircle(x, y, 3, altColor(list.ac[i]));
    tft.setTextColor(altColor(list.ac[i]));
    tft.setTextDatum(TL_DATUM);
    tft.drawString(list.ac[i].label(), x + 6, y - 4, 1);
  }
  tft.drawCircle(RCX, RCY, 2, C_HOME);
}

// Side panel buttons
static const int BTN_ZOOM_Y = 146, BTN_LIST_Y = 180, BTN_BRT_Y = 210, BTN_H = 30;

static void drawPanelStatic() {
  tft.fillRect(PX, 0, PW, SCR_H, C_PANEL);
  button(PX, BTN_ZOOM_Y, PW / 2, BTN_H, "+");
  button(PX + PW / 2, BTN_ZOOM_Y, PW / 2, BTN_H, "-");
  button(PX, BTN_LIST_Y, PW, BTN_H, "LIST");
  button(PX, BTN_BRT_Y, PW, BTN_H, "BRIGHT");
}

static void drawPanelDynamic() {
  char buf[32];
  tft.setTextDatum(TL_DATUM);

  tft.setTextColor(C_DIM, C_PANEL);
  tft.drawString("FLIGHTS", PX + 4, 3, 2);
  tft.setTextPadding(PW - 8);
  tft.setTextColor(TFT_WHITE, C_PANEL);
  snprintf(buf, sizeof(buf), "%u", list.count);
  tft.drawString(buf, PX + 4, 19, 4);

  tft.setTextColor(C_DIM, C_PANEL);
  snprintf(buf, sizeof(buf), "range %dnm", (int)rangeNm());
  tft.drawString(buf, PX + 4, 45, 1);

  // Nearest aircraft
  if (list.count) {
    const Aircraft& a = list.ac[0];
    tft.setTextColor(C_DIM, C_PANEL);
    tft.drawString("NEAREST", PX + 4, 62, 1);
    tft.setTextColor(altColor(a), C_PANEL);
    tft.drawString(a.label(), PX + 4, 72, 2);
    tft.setTextColor(TFT_WHITE, C_PANEL);
    char alt[12], d[8];
    fmtAlt(a, alt, sizeof(alt));
    tft.drawString(alt[0] == 'G' || alt[0] == '-' ? alt : strcat(alt, "ft"), PX + 4, 90, 2);
    fmtDist(a.distNm, d, sizeof(d));
    snprintf(buf, sizeof(buf), "%snm %s", d, geo::compass(a.bearing));
    tft.drawString(buf, PX + 4, 106, 2);
  } else {
    tft.fillRect(PX + 4, 62, PW - 8, 60, C_PANEL);
  }

  // Status, wrapped over two lines of 12 characters
  uint16_t col;
  statusText(buf, sizeof(buf), col);
  tft.setTextColor(col, C_PANEL);
  char l1[13] = "", l2[13] = "";
  strlcpy(l1, buf, sizeof(l1));
  if (strlen(buf) > 12) {
    char* sp = strrchr(l1, ' ');
    if (sp && sp > l1) { *sp = 0; strlcpy(l2, buf + (sp - l1) + 1, sizeof(l2)); }
    else strlcpy(l2, buf + 12, sizeof(l2));
  }
  tft.drawString(l1, PX + 4, 124, 1);
  tft.drawString(l2, PX + 4, 134, 1);
  tft.setTextPadding(0);
}

static void showSettingsAddress() {
  char ip[40];
  snprintf(ip, sizeof(ip), "http://%s", WiFi.localIP().toString().c_str());
  uiSplash("Settings page", ip, "or http://" WEB_HOSTNAME ".local");
  infoUntil = millis() + 6000;
}

static void radarTap(int x, int y) {
  if (x >= PX && y < 60) {  // tap the FLIGHTS header
    showSettingsAddress();
    return;
  }
  if (x >= PX) {
    if (inRect(x, y, PX, BTN_ZOOM_Y, PW / 2, BTN_H) && zoomIdx > 0) zoomIdx--;
    else if (inRect(x, y, PX + PW / 2, BTN_ZOOM_Y, PW / 2, BTN_H) && zoomIdx + 1 < zoomCount) zoomIdx++;
    else if (inRect(x, y, PX, BTN_LIST_Y, PW, BTN_H)) { view = V_LIST; viewDirty = true; return; }
    else if (inRect(x, y, PX, BTN_BRT_Y, PW, BTN_H)) {
      static const uint8_t levels[] = {255, 160, 80, 25};
      int i = 0;
      while (i < 4 && levels[i] > settings.brightness) i++;
      settings.brightness = levels[(i + 1) % 4];
      setBacklight(settings.brightness);
      settingsSave();
      return;
    } else return;
    settings.zoomIdx = zoomIdx;
    settingsSave();
    return;
  }
  // Tap on the radar: pick the closest plane icon.
  int best = -1, bestD = 22 * 22;
  for (int i = 0; i < list.count; i++) {
    float lat, lon;
    int px, py;
    currentPos(list.ac[i], lat, lon);
    if (!toScreen(lat, lon, px, py)) continue;
    int d = (px - x) * (px - x) + (py - y) * (py - y);
    if (d < bestD) { bestD = d; best = i; }
  }
  if (best >= 0) select(list.ac[best]);
}

// ---------------------------------------------------------------------------
// List view
// ---------------------------------------------------------------------------
static const int LIST_Y = 34, ROW_H = 20;

static void drawListRows() {
  for (int r = 0; r < LIST_ROWS; r++) {
    int i = listScroll + r, y = LIST_Y + r * ROW_H;
    uint16_t bg = (r & 1) ? 0x0861 : C_BG;
    tft.fillRect(0, y, SCR_W, ROW_H, bg);
    if (i >= list.count) continue;
    const Aircraft& a = list.ac[i];
    char buf[16];
    int ty = y + 3;
    uint16_t col = altColor(a);

    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(a.emergency ? TFT_RED : TFT_WHITE, bg);
    tft.drawString(a.label(), 4, ty, 2);
    tft.setTextColor(C_ACCENT, bg);
    tft.drawString(a.type[0] ? a.type : "-", 84, ty, 2);

    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(col, bg);
    fmtAlt(a, buf, sizeof(buf));
    tft.drawString(buf, 180, ty, 2);
    drawUpDown(184, y + 9, a.vrateFpm, col);

    tft.setTextColor(TFT_WHITE, bg);
    if (isnan(a.gs)) strcpy(buf, "-");
    else snprintf(buf, sizeof(buf), "%d", (int)roundf(a.gs));
    tft.drawString(buf, 232, ty, 2);

    fmtDist(a.distNm, buf, sizeof(buf));
    tft.drawString(buf, 280, ty, 2);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_DIM, bg);
    tft.drawString(geo::compass(a.bearing), 286, ty, 2);
  }
}

static const int LB_W = SCR_W / 3;

static void drawListStatic() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, 18, C_PANEL);
  tft.setTextColor(TFT_WHITE, C_PANEL);
  tft.setTextDatum(TL_DATUM);
  tft.drawString("NEAREST FLIGHTS", 4, 1, 2);

  tft.setTextColor(C_DIM, C_BG);
  tft.drawString("FLIGHT", 4, 22, 1);
  tft.drawString("TYPE", 84, 22, 1);
  tft.setTextDatum(TR_DATUM);
  tft.drawString("ALT ft", 180, 22, 1);
  tft.drawString("GS kt", 232, 22, 1);
  tft.drawString("DIST nm", 300, 22, 1);

  button(0, BAR_Y, LB_W, BAR_H, "RADAR");
  button(LB_W, BAR_Y, LB_W, BAR_H, "UP");
  button(LB_W * 2, BAR_Y, SCR_W - LB_W * 2, BAR_H, "DOWN");
}

static void drawListHeader() {
  char buf[40], st[32];
  uint16_t col;
  statusText(st, sizeof(st), col);
  tft.setTextDatum(TR_DATUM);
  tft.setTextPadding(170);
  tft.setTextColor(col, C_PANEL);
  snprintf(buf, sizeof(buf), "%u  |  %s", list.count, st);
  tft.drawString(buf, SCR_W - 4, 5, 1);
  tft.setTextPadding(0);
}

static void listTap(int x, int y) {
  if (y >= BAR_Y) {
    if (x < LB_W) { view = V_RADAR; viewDirty = true; }
    else if (x < LB_W * 2) { listScroll = max(0, listScroll - LIST_ROWS); drawListRows(); }
    else if (listScroll + LIST_ROWS < list.count) { listScroll += LIST_ROWS; drawListRows(); }
    return;
  }
  if (y >= LIST_Y) {
    int i = listScroll + (y - LIST_Y) / ROW_H;
    if (i < list.count) select(list.ac[i]);
  }
}

// ---------------------------------------------------------------------------
// Detail view
// ---------------------------------------------------------------------------
static View detailBack = V_RADAR;
static uint32_t detailSig = 0;

static void field(int x, int y, const char* label, const char* value, uint16_t col = TFT_WHITE) {
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_DIM, C_BG);
  tft.drawString(label, x, y, 1);
  tft.setTextColor(col, C_BG);
  tft.drawString(value, x, y + 10, 2);
}

static void drawDetail() {
  int idx = findSelected();
  bool live = idx >= 0;
  if (live) selCopy = list.ac[idx];
  const Aircraft& a = selCopy;
  char buf[48], b2[24];

  RouteInfo route;
  bool haveRoute = a.callsign[0] && netGetRoute(a.callsign, route);
  AirframeInfo frame;
  bool haveFrame = netGetAirframe(a.hex, frame);

  tft.fillScreen(C_BG);

  // Header
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(a.emergency ? TFT_RED : TFT_WHITE, C_BG);
  tft.drawString(a.label(), 8, 6, 4);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString(a.type[0] ? a.type : "", SCR_W - 8, 6, 4);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_DIM, C_BG);
  if (haveRoute && route.found && route.airline[0]) tft.drawString(route.airline, 8, 33, 2);
  else if (haveFrame && frame.found && frame.owner[0]) tft.drawString(frame.owner, 8, 33, 2);
  if (!live) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(TFT_ORANGE, C_BG);
    tft.drawString("out of range", SCR_W - 8, 36, 1);
  }

  // Route
  tft.drawFastHLine(8, 52, SCR_W - 16, C_RING);
  tft.setTextDatum(MC_DATUM);
  if (!ENABLE_ROUTE_LOOKUP || !a.callsign[0]) {
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("No route information", SCR_W / 2, 74, 2);
  } else if (!haveRoute) {
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("Looking up route...", SCR_W / 2, 74, 2);
  } else if (!route.found) {
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("Route unknown", SCR_W / 2, 74, 2);
  } else {
    tft.setTextColor(TFT_WHITE, C_BG);
    tft.drawString(route.fromIata, 70, 68, 4);
    tft.drawString(route.toIata, SCR_W - 70, 68, 4);
    // arrow
    tft.drawFastHLine(120, 68, 80, C_ACCENT);
    tft.fillTriangle(200, 63, 200, 73, 208, 68, C_ACCENT);
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString(route.fromCity, 70, 90, 1);
    tft.drawString(route.toCity, SCR_W - 70, 90, 1);
  }
  tft.drawFastHLine(8, 100, SCR_W - 16, C_RING);

  // Data grid
  const int c1 = 8, c2 = 112, c3 = 216, r1 = 106, r2 = 140, r3 = 174;
  uint16_t ac = altColor(a);
  fmtAlt(a, b2, sizeof(b2), true);
  snprintf(buf, sizeof(buf), "%s%s", b2, a.hasAlt && !a.onGround ? " ft" : "");
  field(c1, r1, "ALTITUDE", buf, ac);
  if (a.vrateFpm > 300 || a.vrateFpm < -300) snprintf(buf, sizeof(buf), "%+d fpm", a.vrateFpm);
  else strcpy(buf, "level");
  field(c2, r1, "VERTICAL", buf);
  if (isnan(a.gs)) strcpy(buf, "-");
  else snprintf(buf, sizeof(buf), "%d kt", (int)roundf(a.gs));
  field(c3, r1, "GROUND SPEED", buf);

  if (isnan(a.track)) strcpy(buf, "-");
  else snprintf(buf, sizeof(buf), "%03d %s", (int)roundf(a.track) % 360, geo::compass(a.track));
  field(c1, r2, "TRACK", buf);
  fmtDist(a.distNm, b2, sizeof(b2));
  snprintf(buf, sizeof(buf), "%s nm %s", b2, geo::compass(a.bearing));
  field(c2, r2, "DISTANCE", buf);
  field(c3, r2, "SQUAWK", a.squawk[0] ? a.squawk : "-", a.emergency ? TFT_RED : TFT_WHITE);

  field(c1, r3, "REGISTRATION", a.reg[0] ? a.reg : "-");
  field(c2, r3, "ICAO HEX", a.hex);
  if (haveFrame && frame.found) {
    snprintf(buf, sizeof(buf), "%s %s", frame.maker, frame.model);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("AIRCRAFT", c1, r3 + 28, 1);
    tft.setTextColor(TFT_WHITE, C_BG);
    tft.drawString(buf, c1 + 54, r3 + 28, 1);
  }
  if (a.category[0]) field(c3, r3, "CATEGORY", a.category);

  button(0, BAR_Y, LB_W, BAR_H, "BACK");
  button(LB_W, BAR_Y, LB_W, BAR_H, "< PREV");
  button(LB_W * 2, BAR_Y, SCR_W - LB_W * 2, BAR_H, "NEXT >");

  detailSig = list.version * 4 + (haveRoute ? 1 : 0) + (haveFrame ? 2 : 0);
}

static void detailTap(int x, int y) {
  if (y < BAR_Y) return;
  if (x < LB_W) {
    view = detailBack;
    viewDirty = true;
    return;
  }
  if (!list.count) return;
  int i = findSelected();
  if (x < LB_W * 2) i = (i <= 0) ? list.count - 1 : i - 1;
  else i = (i < 0 || i + 1 >= list.count) ? 0 : i + 1;
  View back = detailBack;
  select(list.ac[i]);
  detailBack = back;
}

// ---------------------------------------------------------------------------
// Touch
// ---------------------------------------------------------------------------
static bool readTouch(int& x, int& y) {
  if (!ts.touched()) return false;
  TS_Point p = ts.getPoint();
  if (p.z < 300) return false;
  x = constrain(map(p.x, TOUCH_X_MIN, TOUCH_X_MAX, 0, SCR_W - 1), 0, SCR_W - 1);
  y = constrain(map(p.y, TOUCH_Y_MIN, TOUCH_Y_MAX, 0, SCR_H - 1), 0, SCR_H - 1);
  Serial.printf("[touch] raw %d,%d z=%d -> %d,%d\n", p.x, p.y, p.z, x, y);
  return true;
}

bool uiIsTouched() {
  int x, y;
  return readTouch(x, y);
}

static bool longShown = false;  // long-press "setup" message on screen

static void handleTouch() {
  static bool down = false;
  static uint32_t downAt = 0, upAt = 0;
  int x, y;
  bool now = readTouch(x, y);

  if (now && !down && millis() - upAt > 150) {
    down = true;
    downAt = millis();
    longShown = false;
    if (infoUntil) {  // any tap closes the address screen
      infoUntil = 0;
      viewDirty = true;
      return;
    }
    View before = view;
    switch (view) {
      case V_RADAR: radarTap(x, y); break;
      case V_LIST: listTap(x, y); break;
      case V_DETAIL: detailTap(x, y); break;
    }
    if (view == V_DETAIL && before != V_DETAIL) detailBack = before;
  } else if (now && down) {
    if (!longShown && millis() - downAt > 5000) {
      longShown = true;
      uiSplash("Setup", "Release to reboot into", "the WiFi setup portal");
    }
  } else if (!now && down) {
    down = false;
    upAt = millis();
    if (longShown) {
      settingsRequestPortal();
      delay(200);
      ESP.restart();
    }
  }
}

// ---------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------
void uiBegin() {
  if (LED_STATUS) {
    pinMode(PIN_LED_R, OUTPUT);
    pinMode(PIN_LED_G, OUTPUT);
    pinMode(PIN_LED_B, OUTPUT);
    setLed(false, false, false);
  }
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(C_BG);
  ledcSetup(0, 5000, 8);
  ledcAttachPin(PIN_BACKLIGHT, 0);
  setBacklight(settings.brightness);

  touchSpi.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSpi);
  ts.setRotation(1);

  radar.setColorDepth(8);
  spriteOk = radar.createSprite(RADAR, RADAR) != nullptr;
  if (!spriteOk) Serial.println("[ui] sprite alloc failed, using direct drawing");

  // Zoom levels that fit inside the fetch radius
  zoomCount = 0;
  for (uint16_t z : ZOOM_LEVELS_NM) {
    if (z <= settings.radiusNm || zoomCount == 0) zoomCount++;
    else break;
  }
  if (settings.zoomIdx < zoomCount) zoomIdx = settings.zoomIdx;
  else zoomIdx = zoomCount - 1;  // default: widest that fits
}

void uiSplash(const char* title, const char* line1, const char* line2) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString(title, SCR_W / 2, 80, 4);
  tft.setTextColor(TFT_WHITE, C_BG);
  if (line1) tft.drawString(line1, SCR_W / 2, 125, 2);
  if (line2) tft.drawString(line2, SCR_W / 2, 148, 2);
}

void uiShowPortal(const char* apName) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("WiFi setup", SCR_W / 2, 18, 4);
  tft.setTextColor(TFT_WHITE, C_BG);
  tft.drawString("1. On your phone, join the WiFi", SCR_W / 2, 48, 2);
  tft.setTextColor(TFT_YELLOW, C_BG);
  tft.drawString(apName, SCR_W / 2, 72, 4);
  tft.setTextColor(TFT_WHITE, C_BG);
  tft.drawString("password", SCR_W / 2, 96, 2);
  tft.setTextColor(TFT_YELLOW, C_BG);
  tft.drawString(settingsApPassword(), SCR_W / 2, 118, 4);
  tft.setTextColor(TFT_WHITE, C_BG);
  tft.drawString("2. If no page pops up, browse to", SCR_W / 2, 146, 2);
  tft.setTextColor(TFT_YELLOW, C_BG);
  tft.drawString("http://192.168.4.1", SCR_W / 2, 168, 4);
  tft.setTextColor(C_DIM, C_BG);
  tft.drawString("3. Pick your network, enter your", SCR_W / 2, 192, 2);
  tft.drawString("location and press Save", SCR_W / 2, 210, 2);
}

void uiLoop() {
  handleTouch();
  if (longShown) return;  // keep the setup message visible until release
  if (infoUntil) {
    if ((int32_t)(millis() - infoUntil) < 0) return;
    infoUntil = 0;
    viewDirty = true;
  }

  bool fresh = netGetAircraft(list);
  if (fresh && listScroll >= list.count) listScroll = 0;

  static uint32_t lastPanel = 0, lastFrame = 0;
  uint32_t now = millis();

  switch (view) {
    case V_RADAR:
      if (viewDirty) {
        tft.fillScreen(C_BG);
        drawPanelStatic();
        viewDirty = false;
        lastPanel = 0;
      }
      if (now - lastFrame >= (spriteOk ? 50 : 1000)) {
        lastFrame = now;
        spriteOk ? drawRadarSprite() : drawRadarFallback();
      }
      if (fresh || now - lastPanel >= 1000) {
        lastPanel = now;
        drawPanelDynamic();
      }
      break;

    case V_LIST:
      if (viewDirty) {
        drawListStatic();
        drawListRows();
        viewDirty = false;
        lastPanel = 0;
      } else if (fresh) {
        drawListRows();
      }
      if (fresh || now - lastPanel >= 1000) {
        lastPanel = now;
        drawListHeader();
      }
      break;

    case V_DETAIL: {
      if (viewDirty) {
        viewDirty = false;
        drawDetail();
        break;
      }
      // Redraw when new data or a lookup result arrives.
      RouteInfo r;
      AirframeInfo f;
      bool hr = selCopy.callsign[0] && netGetRoute(selCopy.callsign, r);
      bool hf = netGetAirframe(selCopy.hex, f);
      uint32_t sig = list.version * 4 + (hr ? 1 : 0) + (hf ? 2 : 0);
      if (sig != detailSig && now - lastPanel > 300) {
        lastPanel = now;
        drawDetail();
      }
      if (now - lastFrame >= 1000) {
        lastFrame = now;
        uint16_t c;
        char b[32];
        statusText(b, sizeof(b), c);  // keeps the LED current
      }
      break;
    }
  }
}
