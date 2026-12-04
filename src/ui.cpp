#include "ui.h"
#include "aircraft.h"
#include "net.h"
#include "settings.h"
#include "web.h"
#include "map.h"
#include <SPI.h>
#include <WiFi.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <TJpg_Decoder.h>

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
static SPIClass touchSpi(VSPI);
static XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

enum View { V_RADAR, V_LIST, V_DETAIL, V_CLOCK };
static bool clockNight = false;     // night clock is up because it's night (dim it)
static uint32_t lastPlaneMs = 0;    // last time any plane was in range
static uint32_t clockWakeUntil = 0; // a tap keeps the clock away until then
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

// Auto-zoom: smallest range that fits the AUTOZOOM_PLANES nearest airborne
// planes. Zooms out at once, but only zooms in once two fetches agree, so it
// doesn't pump in and out.
static void autoZoomUpdate(bool now = false) {
  static int pending = -1;
  if (!settings.autoZoom || !zoomCount) return;
  float far = -1;
  int n = 0;
  for (int i = 0; i < list.count && n < AUTOZOOM_PLANES; i++)  // list is nearest first
    if (!list.ac[i].onGround) { far = list.ac[i].distNm; n++; }
  int target = zoomCount - 1;
  if (n > 0)
    for (int z = 0; z < zoomCount; z++)
      if (ZOOM_LEVELS_NM[z] * 0.85f >= far) { target = z; break; }
  if (target > zoomIdx || now || target == pending) {
    zoomIdx = target;
    pending = -1;
  } else if (target < zoomIdx) {
    pending = target;
  } else {
    pending = -1;
  }
}

// Where to look from home: compass direction and angle above the horizon,
// allowing for the curve of the Earth (which hides distant low planes).
static bool lookAngle(const Aircraft& a, float& bearing, float& elevDeg) {
  if (!a.hasAlt || a.onGround) return false;
  float lat, lon;
  currentPos(a, lat, lon);
  float dFt = geo::distanceNm(settings.lat, settings.lon, lat, lon) * 6076.12f;
  bearing = geo::bearingDeg(settings.lat, settings.lon, lat, lon);
  float hFt = a.altGeomFt != INT32_MIN ? a.altGeomFt : a.altFt;  // GPS height is closer to true
  const float EARTH_FT = 20.9e6f;
  float drop = dFt * dFt / (2 * EARTH_FT);
  elevDeg = atan2f(hFt - drop, dFt) * geo::RAD2DEG;
  return true;
}

// e.g. "NE, 35 deg up" (the fonts have no degree sign)
static void fmtLook(const Aircraft& a, char* buf, size_t len, bool comma = true) {
  float b, e;
  if (!lookAngle(a, b, e)) snprintf(buf, len, "-");
  else if (e >= 80) snprintf(buf, len, "straight up");
  else if (e < 0.5f) snprintf(buf, len, "%s%s below horizon", geo::compass(b), comma ? "," : "");
  else snprintf(buf, len, "%s%s %d deg up", geo::compass(b), comma ? "," : "", (int)roundf(e));
}

// Returns false if outside the radar circle.
// East/north offset of a position from home, in nautical miles.
static void offsetNm(float lat, float lon, float& dx, float& dy) {
  dy = (lat - settings.lat) * 60.0f;
  dx = (lon - settings.lon) * 60.0f * cosf(settings.lat * geo::DEG2RAD);
}

static bool toScreenNm(float dx, float dy, int& x, int& y) {
  float k = RR / rangeNm();
  x = RCX + (int)roundf(dx * k);
  y = RCY - (int)roundf(dy * k);
  float r2 = (dx * dx + dy * dy) * k * k;
  return r2 <= (float)(RR + 2) * (RR + 2);
}

static bool toScreen(float lat, float lon, int& x, int& y) {
  float dx, dy;
  offsetNm(lat, lon, dx, dy);
  return toScreenNm(dx, dy, x, y);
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
}

// ---------------------------------------------------------------------------
// Backlight: fixed level, or automatic from the light sensor
// ---------------------------------------------------------------------------
static float ldrAvg = -1;
static int ldrRaw = 0;
static float backlight = DEFAULT_BRIGHTNESS ? DEFAULT_BRIGHTNESS : 200;

int uiLightReading() { return ldrAvg < 0 ? ldrRaw : (int)ldrAvg; }

static void updateBacklight() {
  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();
  ldrRaw = analogRead(PIN_LDR);
  ldrAvg = ldrAvg < 0 ? ldrRaw : ldrAvg * 0.95f + ldrRaw * 0.05f;  // ~2 s smoothing

  float target;
  if (settings.brightness) {
    target = settings.brightness;
  } else {
    // 0 at the "dark" calibration reading, 1 at the "bright" one (either may be larger)
    float b = settings.ldrBright, d = settings.ldrDark;
    float t = fabsf(b - d) < 1 ? 1 : (ldrAvg - d) / (b - d);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    target = AUTO_BRIGHT_MIN + (AUTO_BRIGHT_MAX - AUTO_BRIGHT_MIN) * t * t;  // eyes are logarithmic-ish
  }
  if (view == V_CLOCK && clockNight && target > CLOCK_MAX_BRIGHT) target = CLOCK_MAX_BRIGHT;
  backlight += (target - backlight) * (settings.brightness ? 1.0f : 0.15f);  // glide when automatic
  setBacklight((uint8_t)roundf(backlight));
}

static const char* brightLabel() {
  static char buf[12];
  if (!settings.brightness) return "AUTO";
  snprintf(buf, sizeof(buf), "%d%%", (int)roundf(settings.brightness * 100 / 255.0f));
  return buf;
}

// ---------------------------------------------------------------------------
// Alerts: planes about to pass overhead, and notable aircraft
// ---------------------------------------------------------------------------
enum AlertKind : uint8_t { AK_NONE, AK_OVERHEAD, AK_HELI, AK_RARE, AK_MILITARY, AK_EMERGENCY };

struct ActiveAlert {
  char hex[7];
  AlertKind kind;
  uint32_t until;
};
static ActiveAlert alert = {"", AK_NONE, 0};
static struct { char hex[7]; uint8_t kind; uint32_t at; } alertLog[24];
static int alertLogNext = 0;

static uint16_t alertColor(AlertKind k) {
  switch (k) {
    case AK_OVERHEAD: return tft.color565(0, 130, 60);
    case AK_HELI: return tft.color565(170, 130, 0);
    case AK_RARE: return tft.color565(150, 0, 160);
    case AK_MILITARY: return tft.color565(30, 80, 200);
    case AK_EMERGENCY: return tft.color565(200, 0, 0);
    default: return C_PANEL;
  }
}

static const char* alertName(AlertKind k) {
  switch (k) {
    case AK_OVERHEAD: return "OVERHEAD";
    case AK_HELI: return "HELICOPTER";
    case AK_RARE: return "RARE TYPE";
    case AK_MILITARY: return "MILITARY";
    case AK_EMERGENCY: return "EMERGENCY";
    default: return "";
  }
}

// Is code in a comma separated list?
static bool inTypeList(const char* list, const char* code) {
  size_t n = strlen(code);
  if (!n) return false;
  for (const char* p = list; *p;) {
    const char* e = strchr(p, ',');
    size_t len = e ? (size_t)(e - p) : strlen(p);
    if (len == n && !strncmp(p, code, n)) return true;
    if (!e) break;
    p = e + 1;
  }
  return false;
}

// Notable kind regardless of whether that alert is switched on (for radar marks)
static AlertKind notableKind(const Aircraft& a) {
  if (a.emergency) return AK_EMERGENCY;
  if (a.dbFlags & DBF_MILITARY) return AK_MILITARY;
  if (inTypeList(settings.rareTypes, a.type)) return AK_RARE;
  if (!strcmp(a.category, "A7") || inTypeList(HELI_TYPES, a.type)) return AK_HELI;
  return AK_NONE;
}

static bool alertEnabled(AlertKind k) {
  switch (k) {
    case AK_OVERHEAD: return settings.alerts & ALERT_OVERHEAD;
    case AK_HELI: return settings.alerts & ALERT_HELI;
    case AK_RARE: return settings.alerts & ALERT_RARE;
    case AK_MILITARY: return settings.alerts & ALERT_MILITARY;
    case AK_EMERGENCY: return settings.alerts & ALERT_EMERGENCY;
    default: return false;
  }
}

// Closest approach to home if the plane keeps its course and speed.
// Returns false if it isn't moving in a predictable way.
static bool closestApproach(const Aircraft& a, float& secs, float& nm) {
  if (a.onGround || isnan(a.gs) || isnan(a.track) || a.gs < 40) return false;
  float lat, lon, dx, dy;
  currentPos(a, lat, lon);
  offsetNm(lat, lon, dx, dy);
  float t = a.track * geo::DEG2RAD;
  float vx = a.gs * sinf(t) / 3600.0f, vy = a.gs * cosf(t) / 3600.0f;  // nm per second
  float v2 = vx * vx + vy * vy;
  secs = -(dx * vx + dy * vy) / v2;
  float cx = dx + vx * secs, cy = dy + vy * secs;
  nm = sqrtf(cx * cx + cy * cy);
  return true;
}

static bool recentlyAlerted(const char* hex, AlertKind k) {
  for (auto& e : alertLog)
    if (e.kind == k && !strcmp(e.hex, hex) && millis() - e.at < ALERT_REPEAT_MIN * 60000UL) return true;
  return false;
}

static int findHex(const char* hex) {
  for (int i = 0; i < list.count; i++)
    if (!strcmp(list.ac[i].hex, hex)) return i;
  return -1;
}

static void checkAlerts() {
  static uint32_t last = 0;
  if (millis() - last < 1000) return;
  last = millis();

  int cur = alert.kind != AK_NONE ? findHex(alert.hex) : -1;
  if (alert.kind != AK_NONE && ((int32_t)(millis() - alert.until) >= 0 || cur < 0)) {
    alert.kind = AK_NONE;  // expired, or the plane left the list
    viewDirty = viewDirty || view == V_LIST;
  }

  int best = -1;
  AlertKind bestKind = AK_NONE;
  float bestSecs = 0;
  for (int i = 0; i < list.count; i++) {
    const Aircraft& a = list.ac[i];
    AlertKind k = notableKind(a);
    if (k != AK_NONE && alertEnabled(k) && k > bestKind && !recentlyAlerted(a.hex, k)) {
      best = i;
      bestKind = k;
    }
    float secs, nm;
    if (bestKind < AK_OVERHEAD && alertEnabled(AK_OVERHEAD) && a.hasAlt &&
        a.altFt <= settings.overheadMaxFt && closestApproach(a, secs, nm) &&
        nm <= settings.overheadNm && secs > -5 && secs < ALERT_LOOKAHEAD_SEC &&
        !recentlyAlerted(a.hex, AK_OVERHEAD)) {
      best = i;
      bestKind = AK_OVERHEAD;
      bestSecs = secs;
    }
  }
  if (best < 0 || bestKind <= alert.kind) return;

  strlcpy(alert.hex, list.ac[best].hex, sizeof(alert.hex));
  alert.kind = bestKind;
  uint32_t show = bestKind == AK_OVERHEAD ? (uint32_t)(bestSecs + 25) : ALERT_SHOW_SEC;
  alert.until = millis() + constrain(show, 10u, 180u) * 1000UL;
  auto& e = alertLog[alertLogNext];
  strlcpy(e.hex, alert.hex, sizeof(e.hex));
  e.kind = bestKind;
  e.at = millis();
  alertLogNext = (alertLogNext + 1) % (int)(sizeof(alertLog) / sizeof(alertLog[0]));
  Serial.printf("[alert] %s %s\n", alertName(bestKind), list.ac[best].label());
}

// Two lines describing the active alert. Returns false if there is none.
static bool alertText(char* l1, size_t n1, char* l2, size_t n2) {
  if (alert.kind == AK_NONE) return false;
  int i = findHex(alert.hex);
  if (i < 0) return false;
  const Aircraft& a = list.ac[i];
  char alt[16];
  fmtAlt(a, alt, sizeof(alt), true);
  if (alert.kind == AK_OVERHEAD) {
    float secs, nm;
    if (closestApproach(a, secs, nm) && secs > 8)
      snprintf(l1, n1, "%s overhead in %ds", a.label(), (int)secs);
    else
      snprintf(l1, n1, "%s overhead now", a.label());
    char look[24];
    fmtLook(a, look, sizeof(look), false);
    snprintf(l2, n2, "%s %s ft  look %s", a.type[0] ? a.type : "", alt, look);
  } else {
    snprintf(l1, n1, "%s  %s", alertName(alert.kind), a.label());
    char d[8], look[24];
    fmtDist(a.distNm, d, sizeof(d));
    fmtLook(a, look, sizeof(look), false);
    snprintf(l2, n2, "%s %s ft %snm, look %s", a.type[0] ? a.type : "", alt, d, look);
  }
  return true;
}

// LED: blinking alert colour, else red on errors, blue while fetching.
static void updateLed() {
  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();
  if (alert.kind != AK_NONE) {
    bool on = (millis() / 300) & 1;
    bool r = alert.kind == AK_EMERGENCY || alert.kind == AK_HELI || alert.kind == AK_RARE;
    bool g = alert.kind == AK_OVERHEAD || alert.kind == AK_HELI;
    bool b = alert.kind == AK_MILITARY || alert.kind == AK_RARE;
    setLed(on && r, on && g, on && b);
    return;
  }
  NetStatus st = netGetStatus();
  setLed(st.error[0] != 0, false, st.fetching);
}

// ---------------------------------------------------------------------------
// Radar view
// ---------------------------------------------------------------------------
// The radar is drawn in full 16-bit colour as 6 horizontal strips of 240x40,
// using two strip buffers: while one strip is sent to the screen by DMA the
// next one is being drawn. Uses a third of the memory of a full 240x240
// frame, with smooth colour gradients and fast updates (less tearing).
static const int STRIP_H = 40, STRIPS = RADAR / STRIP_H;  // 2 x 19 KB
static TFT_eSprite stripA(&tft), stripB(&tft);
static TFT_eSprite* strips[2] = {&stripA, &stripB};
static bool stripsOk = false, dmaOk = false;

static const uint32_t SWEEP_MS = SWEEP_SECONDS * 1000UL;  // one revolution

// Per-frame precomputed aircraft state
struct Blip {
  int16_t x, y;
  bool on;
  float sinceSweep;  // degrees the sweep has moved past this plane
  uint8_t kind;      // AlertKind: notable aircraft get a coloured marker
};
static Blip blips[MAX_AIRCRAFT];

// Short position history per aircraft. Slots are stable (matched by hex on
// each fetch); trailOf[i] gives the slot for list.ac[i]. Points are stored as
// east/north offsets from home in 1/100 nm to keep memory small.
static const int TRAIL_N = 8;
struct Trail {
  char hex[7];
  uint8_t n;
  uint32_t seenVer;
  int16_t x[TRAIL_N], y[TRAIL_N];
};
static Trail trails[MAX_AIRCRAFT];
static int8_t trailOf[MAX_AIRCRAFT];
static int16_t trailX[MAX_AIRCRAFT][TRAIL_N], trailY[MAX_AIRCRAFT][TRAIL_N];
static bool trailOn[MAX_AIRCRAFT][TRAIL_N];

static void trailAppend(Trail& t, const Aircraft& a) {
  float dx, dy;
  offsetNm(a.lat, a.lon, dx, dy);
  int16_t x = (int16_t)constrain((int)roundf(dx * 100), -32000, 32000);
  int16_t y = (int16_t)constrain((int)roundf(dy * 100), -32000, 32000);
  if (t.n && t.x[t.n - 1] == x && t.y[t.n - 1] == y) return;  // hasn't moved
  if (t.n == TRAIL_N) {
    memmove(t.x, t.x + 1, sizeof(int16_t) * (TRAIL_N - 1));
    memmove(t.y, t.y + 1, sizeof(int16_t) * (TRAIL_N - 1));
    t.n--;
  }
  t.x[t.n] = x;
  t.y[t.n] = y;
  t.n++;
}

// Called on every fresh fetch.
static void updateTrails() {
  const uint32_t v = list.version;
  for (int i = 0; i < list.count; i++) {
    trailOf[i] = -1;
    for (int j = 0; j < MAX_AIRCRAFT; j++)
      if (trails[j].n && !strcmp(trails[j].hex, list.ac[i].hex)) {
        trailOf[i] = j;
        trails[j].seenVer = v;
        break;
      }
  }
  for (auto& t : trails)
    if (t.seenVer != v) t.n = 0;  // aircraft gone: free the slot
  int next = 0;
  for (int i = 0; i < list.count; i++) {
    if (trailOf[i] < 0) {
      while (next < MAX_AIRCRAFT && trails[next].n) next++;
      if (next >= MAX_AIRCRAFT) continue;
      Trail& t = trails[next];
      strlcpy(t.hex, list.ac[i].hex, sizeof(t.hex));
      t.n = 0;
      t.seenVer = v;
      trailOf[i] = next;
    }
    trailAppend(trails[trailOf[i]], list.ac[i]);  // n >= 1 now, so the slot is taken
  }
}

static uint16_t scale565(uint16_t c, float f) {
  if (f >= 1) return c;
  if (f <= 0) return 0;
  uint16_t r = ((c >> 11) & 31) * f, g = ((c >> 5) & 63) * f, b = (c & 31) * f;
  return (r << 11) | (g << 5) | b;
}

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
  int bx = x - sx * 1.5f, by = y - cy * 1.5f;
  s.fillTriangle(nx, ny, lx, ly, bx, by, col);
  s.fillTriangle(nx, ny, rx, ry, bx, by, col);
}

struct FrameState {
  float sweepDeg;
  bool labels;
  bool blink;
};

static bool mapReady = false;
static const uint16_t C_COAST = 0x2A6F;    // muted blue
static const uint16_t C_RUNWAY = 0x7BCF;   // grey
static const uint16_t C_AIRPORT = 0x8C71;  // light grey

static void drawMapStrip(TFT_eSprite& s, int oy) {
  const float k = RR / rangeNm();
  const float lim2 = (float)RR * RR;
  float xs[32], ys[32];

  for (int i = 0; i < mapCoastChunks(); i++) {
    MapBox b = mapCoastBounds(i);
    float top = RCY - b.y1 * k - oy, bottom = RCY - b.y0 * k - oy;
    if (bottom < 0 || top > STRIP_H) continue;  // not in this strip
    if (RCX + b.x1 * k < 0 || RCX + b.x0 * k > RADAR) continue;
    int n = mapCoastPoints(i, xs, ys, 32);
    int px = 0, py = 0;
    bool pin = false;
    for (int j = 0; j < n; j++) {
      float fx = xs[j] * k, fy = ys[j] * k;
      bool in = fx * fx + fy * fy <= lim2;
      int x = RCX + (int)fx, y = RCY - (int)fy - oy;
      if (j && in && pin) s.drawLine(px, py, x, y, C_COAST);
      px = x;
      py = y;
      pin = in;
    }
  }

  for (int i = 0; i < mapRunways(); i++) {
    float x1, y1, x2, y2;
    mapRunway(i, x1, y1, x2, y2);
    x1 *= k; y1 *= k; x2 *= k; y2 *= k;
    if (x1 * x1 + y1 * y1 > lim2 || x2 * x2 + y2 * y2 > lim2) continue;
    int ax = RCX + (int)x1, ay = RCY - (int)y1 - oy, bx = RCX + (int)x2, by = RCY - (int)y2 - oy;
    if ((ay < -2 && by < -2) || (ay > STRIP_H + 2 && by > STRIP_H + 2)) continue;
    s.drawLine(ax, ay, bx, by, C_RUNWAY);
    // second pixel row/column so runways read as solid bars
    if (abs(bx - ax) > abs(by - ay)) s.drawLine(ax, ay + 1, bx, by + 1, C_RUNWAY);
    else s.drawLine(ax + 1, ay, bx + 1, by, C_RUNWAY);
  }

  s.setTextDatum(TL_DATUM);
  s.setTextColor(C_AIRPORT);
  for (int i = 0; i < mapAirports(); i++) {
    float x, y;
    char code[5];
    uint8_t kind;
    mapAirport(i, x, y, code, kind);
    if (kind != 1 && rangeNm() > 20) continue;  // medium airports only when zoomed in
    x *= k;
    y *= k;
    if (x * x + y * y > lim2) continue;
    int tx = RCX + (int)x + 5, ty = RCY - (int)y - oy + 3;
    if (ty > STRIP_H || ty < -8) continue;
    s.drawString(code, tx, ty, 1);
  }
}

static void drawAlertBanner(TFT_eSprite& s, int oy) {
  char l1[48], l2[64];
  if (!alertText(l1, sizeof(l1), l2, sizeof(l2))) return;
  const int h = 28;
  if (oy >= h) return;
  uint16_t bg = alertColor(alert.kind);
  s.fillRoundRect(2, 2 - oy, RADAR - 4, h, 5, bg);
  s.setTextDatum(TL_DATUM);
  s.setTextColor(TFT_WHITE, bg);
  s.drawString(l1, 8, 4 - oy, 2);
  s.drawString(l2, 8, 19 - oy, 1);
}

static void drawStrip(TFT_eSprite& s, int oy, const FrameState& f) {
  const int cy = RCY - oy;  // radar centre in strip coordinates
  char buf[16];
  s.fillSprite(C_BG);

  // Sweep: a sharp line, optionally with a fading wedge behind it.
  if (RADAR_SWEEP) {
    const int steps = 35;
    const float stepDeg = (float)SWEEP_GLOW_DEG / steps;
    for (int k = steps - 1; SWEEP_GLOW_DEG > 0 && k >= 0; k--) {
      float a0 = (f.sweepDeg - k * stepDeg) * geo::DEG2RAD;
      float a1 = (f.sweepDeg - (k + 1) * stepDeg) * geo::DEG2RAD;
      float fade = 1.0f - (float)k / steps;
      fade = fade * fade;
      uint16_t c = tft.color565(0, 8 + 70 * fade, 4 + 30 * fade);
      s.fillTriangle(RCX, cy, RCX + sinf(a0) * RR, cy - cosf(a0) * RR,
                     RCX + sinf(a1) * RR, cy - cosf(a1) * RR, c);
    }
    float a = f.sweepDeg * geo::DEG2RAD;
    s.drawLine(RCX, cy, RCX + sinf(a) * RR, cy - cosf(a) * RR, tft.color565(40, 200, 90));
  }

  if (mapReady && settings.showMap) drawMapStrip(s, oy);

  // Range rings, crosshair, bezel ticks
  for (int i = 1; i <= 3; i++) s.drawCircle(RCX, cy, RR * i / 3, i == 3 ? 0x0360 : C_RING);
  s.drawFastHLine(RCX - RR, cy, RR * 2, C_RING);
  s.drawFastVLine(RCX, cy - RR, RR * 2, C_RING);
  for (int d = 0; d < 360; d += 10) {
    float a = d * geo::DEG2RAD;
    int len = (d % 30 == 0) ? 5 : 2;
    s.drawLine(RCX + sinf(a) * (RR - len), cy - cosf(a) * (RR - len), RCX + sinf(a) * RR,
               cy - cosf(a) * RR, 0x0360);
  }
  s.setTextColor(C_RING_TXT);
  s.setTextDatum(TL_DATUM);
  for (int i = 1; i <= 3; i++) {
    float nm = rangeNm() * i / 3;
    if (nm < 10 && fmodf(nm, 1) > 0.05f) snprintf(buf, sizeof(buf), "%.1f", nm);
    else snprintf(buf, sizeof(buf), "%d", (int)roundf(nm));
    int r = RR * i / 3;
    s.drawString(buf, RCX + r * 0.707f + 2, cy + r * 0.707f - 2, 1);
  }
  s.setTextDatum(MC_DATUM);
  s.drawString("N", RCX, 6 - oy, 1);
  s.drawString("S", RCX, RADAR - 5 - oy, 1);
  s.drawString("E", RADAR - 5, cy, 1);
  s.drawString("W", 5, cy, 1);

  // Trails (oldest point dimmest), ending at the plane's current position
  for (int i = 0; PLANE_TRAILS && i < list.count; i++) {
    const Blip& b = blips[i];
    int n = trailOf[i] >= 0 ? trails[trailOf[i]].n : 0;
    if (!b.on || n == 0) continue;
    uint16_t col = altColor(list.ac[i]);
    for (int k = 0; k < n; k++) {
      int x1 = trailX[i][k], y1 = trailY[i][k];
      int x2 = k + 1 < n ? trailX[i][k + 1] : b.x;
      int y2 = k + 1 < n ? trailY[i][k + 1] : b.y;
      bool on2 = k + 1 < n ? trailOn[i][k + 1] : true;
      if (!trailOn[i][k] || !on2) continue;
      uint16_t c = scale565(col, 0.12f + 0.4f * (k + 1) / n);
      s.drawLine(x1, y1 - oy, x2, y2 - oy, c);
    }
  }

  // Aircraft, far-to-near so the closest are on top
  for (int i = list.count - 1; i >= 0; i--) {
    const Blip& b = blips[i];
    if (!b.on) continue;
    const Aircraft& a = list.ac[i];
    int x = b.x, y = b.y - oy;
    uint16_t col = altColor(a);

    // 1-minute speed vector
    if (!isnan(a.gs) && !isnan(a.track) && !a.onGround) {
      float len = (a.gs / 60.0f) * RR / rangeNm();
      if (len > 2) {
        float t = a.track * geo::DEG2RAD;
        s.drawLine(x, y, x + sinf(t) * len, y - cosf(t) * len, scale565(col, 0.45f));
      }
    }
    if (y < -24 || y > STRIP_H + 24) continue;  // nothing else reaches this strip

    // Phosphor effect: brightest just after the sweep passes, with a ping ring.
    float glow = 1.0f;
    if (RADAR_SWEEP) {
      float d = 1.0f - b.sinceSweep / 360.0f;
      glow = 0.6f + 0.4f * d * d * d;
      if (b.sinceSweep < 30) s.drawCircle(x, y, 5 + b.sinceSweep / 3, scale565(col, 1.0f - b.sinceSweep / 30));
    }
    drawPlaneIcon(s, x, y, a.track, scale565(col, glow));

    if (a.emergency && f.blink) s.drawCircle(x, y, 11, TFT_RED);
    if (selValid && strcmp(a.hex, selHex) == 0) s.drawCircle(x, y, 10, TFT_WHITE);
    if (b.kind >= AK_HELI && b.kind != AK_EMERGENCY) {  // military / rare / helicopter marker
      uint16_t mc = alertColor((AlertKind)b.kind);
      s.drawRect(x - 9, y - 9, 19, 19, mc);
      s.drawRect(x - 8, y - 8, 17, 17, mc);
    }

    if (f.labels) {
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
  s.drawFastHLine(RCX - 4, cy, 9, C_HOME);
  s.drawFastVLine(RCX, cy - 4, 9, C_HOME);
  s.drawCircle(RCX, cy, 2, C_HOME);

  drawAlertBanner(s, oy);
}

static void drawRadarStrips() {
  FrameState f;
  f.sweepDeg = (millis() % SWEEP_MS) * 360.0f / SWEEP_MS;
  f.blink = (millis() / 400) & 1;

  int visible = 0;
  for (int i = 0; i < list.count; i++) {
    Blip& b = blips[i];
    float lat, lon;
    int x, y;
    currentPos(list.ac[i], lat, lon);
    b.on = toScreen(lat, lon, x, y);
    b.x = x;
    b.y = y;
    if (b.on) visible++;
    float brg = atan2f(x - RCX, RCY - y) * geo::RAD2DEG;
    b.sinceSweep = fmodf(f.sweepDeg - brg + 720.0f, 360.0f);
    b.kind = notableKind(list.ac[i]);
    if (trailOf[i] >= 0) {
      const Trail& t = trails[trailOf[i]];
      for (int k = 0; k < t.n; k++) {
        trailOn[i][k] = toScreenNm(t.x[k] / 100.0f, t.y[k] / 100.0f, x, y);
        trailX[i][k] = x;
        trailY[i][k] = y;
      }
    }
  }
  f.labels = visible <= 25;

  if (dmaOk) tft.startWrite();
  for (int n = 0; n < STRIPS; n++) {
    // Strip n-1 may still be going out by DMA from the other buffer.
    TFT_eSprite& sp = *strips[n & 1];
    drawStrip(sp, n * STRIP_H, f);
    if (dmaOk) tft.pushImageDMA(0, n * STRIP_H, RADAR, STRIP_H, (uint16_t*)sp.getPointer());
    else sp.pushSprite(0, n * STRIP_H);
  }
  if (dmaOk) {
    tft.dmaWait();
    tft.endWrite();
  }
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
  button(PX, BTN_BRT_Y, PW, BTN_H, brightLabel());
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
  if (settings.autoZoom) tft.setTextColor(C_ACCENT, C_PANEL);
  snprintf(buf, sizeof(buf), settings.autoZoom ? "AUTO %dnm" : "range %dnm", (int)rangeNm());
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
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Settings page", SCR_W / 2, 30, 4);
  tft.setTextColor(TFT_YELLOW, C_BG);
  tft.drawString(ip, SCR_W / 2, 72, 4);
  tft.setTextColor(C_DIM, C_BG);
  tft.drawString("or http://" WEB_HOSTNAME ".local", SCR_W / 2, 100, 2);
  tft.setTextColor(TFT_WHITE, C_BG);
  tft.drawString("Username", SCR_W / 2 - 70, 140, 2);
  tft.drawString("Password", SCR_W / 2 + 70, 140, 2);
  tft.setTextColor(TFT_YELLOW, C_BG);
  tft.drawString(WEB_USER, SCR_W / 2 - 70, 164, 4);
  const char* pw = settingsWebPassword();
  if (tft.textWidth(pw, 4) <= 150) tft.drawString(pw, SCR_W / 2 + 70, 164, 4);
  else if (tft.textWidth(pw, 2) <= 150) tft.drawString(pw, SCR_W / 2 + 70, 164, 2);
  else {
    tft.setTextDatum(MC_DATUM);
    tft.drawString(pw, SCR_W / 2, 186, 2);  // very long: full width, own line
  }
  tft.setTextColor(C_DIM, C_BG);
  tft.drawString("Tap anywhere to go back", SCR_W / 2, 210, 2);
  infoUntil = millis() + 15000;
}

static void radarTap(int x, int y) {
  if (x >= PX && y < 40) {  // tap the FLIGHTS header
    showSettingsAddress();
    return;
  }
  if (x >= PX && y < 60) {  // tap the range: auto-zoom on/off
    settings.autoZoom = !settings.autoZoom;
    settingsSave();
    if (settings.autoZoom) autoZoomUpdate(true);
    drawPanelDynamic();
    return;
  }
  if (x >= PX) {
    bool plus = inRect(x, y, PX, BTN_ZOOM_Y, PW / 2, BTN_H);
    bool minus = inRect(x, y, PX + PW / 2, BTN_ZOOM_Y, PW / 2, BTN_H);
    if ((plus || minus) && settings.autoZoom) settings.autoZoom = false;  // back to manual
    if (plus && zoomIdx > 0) zoomIdx--;
    else if (minus) {
      if (zoomIdx + 1 < zoomCount) zoomIdx++;
      else {  // already showing the whole fetch radius
        char title[24], ip[40];
        snprintf(title, sizeof(title), "Max range %u nm", settings.radiusNm);
        snprintf(ip, sizeof(ip), "on http://%s", WiFi.localIP().toString().c_str());
        uiSplash(title, "To see further, raise Radius", ip);
        infoUntil = millis() + 4000;
        return;
      }
    }
    else if (inRect(x, y, PX, BTN_LIST_Y, PW, BTN_H)) { view = V_LIST; viewDirty = true; return; }
    else if (inRect(x, y, PX, BTN_BRT_Y, PW, BTN_H)) {
      // AUTO -> 100% -> 60% -> 30% -> 10% -> AUTO
      static const uint8_t levels[] = {0, 255, 153, 77, 26};
      int i = 0;
      while (i < 5 && levels[i] != settings.brightness) i++;
      settings.brightness = levels[(i + 1) % 5];
      button(PX, BTN_BRT_Y, PW, BTN_H, brightLabel());
      settingsSave();
      return;
    } else return;
    settings.zoomIdx = zoomIdx;
    settingsSave();
    return;
  }
  // Tap the alert banner: open that plane
  if (alert.kind != AK_NONE && y < 30) {
    int i = findHex(alert.hex);
    if (i >= 0) { select(list.ac[i]); return; }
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
  static bool bannerShown = false;
  char l1[48], l2[64];
  if (alertText(l1, sizeof(l1), l2, sizeof(l2))) {
    uint16_t bg = alertColor(alert.kind);
    tft.fillRect(0, 0, SCR_W, 18, bg);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_WHITE, bg);
    tft.drawString(l1, 4, 1, 2);
    bannerShown = true;
    return;
  }
  if (bannerShown) {  // alert over: restore the title bar
    bannerShown = false;
    tft.fillRect(0, 0, SCR_W, 18, C_PANEL);
    tft.setTextColor(TFT_WHITE, C_PANEL);
    tft.setTextDatum(TL_DATUM);
    tft.drawString("NEAREST FLIGHTS", 4, 1, 2);
  }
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
  if (y < 20 && alert.kind != AK_NONE) {  // alert in the title bar: open that plane
    int i = findHex(alert.hex);
    if (i >= 0) select(list.ac[i]);
    return;
  }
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
// Detail view: three pages about the selected aircraft
// ---------------------------------------------------------------------------
enum DetailPage : uint8_t { P_FLIGHT, P_DATA, P_AIRCRAFT, P_COUNT };
static View detailBack = V_RADAR;
static uint8_t detailPage = P_FLIGHT;
static bool detailClear = true;     // wipe and redraw everything
static uint32_t detailSig = 0;      // state the screen currently shows
static bool photoDrawn = false;
static uint32_t lastHeardDrawn = 0;
static const int DB_W = SCR_W / 4;  // bottom bar: BACK | PAGE | < PREV | NEXT >
static const int HDR_H = 50;

// Photo box on the AIRCRAFT page
static const int PH_X = 8, PH_Y = 56, PH_W = 150, PH_H = 100;
static int photoOffX = 0, photoOffY = 0;

static bool jpegBlock(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  if (y >= PH_Y + PH_H) return false;  // below the box: stop decoding
  if (x >= PH_X + PH_W) return true;
  if (y + h > PH_Y + PH_H) h = PH_Y + PH_H - y;
  tft.pushImage(x, y, w, h, bitmap);
  return true;
}

static void drawPhoto(const uint8_t* jpg, size_t len) {
  uint16_t w = 0, h = 0;
  TJpgDec.getJpgSize(&w, &h, jpg, len);
  int ox = w < PH_W ? (PH_W - w) / 2 : 0, oy = h < PH_H ? (PH_H - h) / 2 : 0;
  tft.fillRect(PH_X, PH_Y, PH_W, PH_H, C_BG);
  if (TJpgDec.drawJpg(PH_X + ox, PH_Y + oy, jpg, len) != JDR_OK) {
    tft.fillRect(PH_X, PH_Y, PH_W, PH_H, C_BG);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("Can't show this photo", PH_X + PH_W / 2, PH_Y + PH_H / 2, 2);
  }
}

// Draws text cut to fit maxW pixels ("..." added), padding the rest of the
// width with the background so old text is overwritten without flicker.
static void putText(const char* text, int x, int y, int font, uint16_t col, int maxW,
                    uint8_t datum = TL_DATUM) {
  char buf[64];
  strlcpy(buf, text, sizeof(buf));
  if (tft.textWidth(buf, font) > maxW) {
    int n = strlen(buf);
    while (n > 0 && tft.textWidth(buf, font) > maxW) {
      buf[--n] = 0;
      if (n >= 2) { buf[n - 1] = '.'; buf[n - 2] = '.'; }
    }
  }
  tft.setTextDatum(datum);
  tft.setTextColor(col, C_BG);
  tft.setTextPadding(maxW);
  tft.drawString(buf, x, y, font);
  tft.setTextPadding(0);
}

static const int COL_W = 100;
static void field(int x, int y, const char* label, const char* value, uint16_t col = TFT_WHITE,
                  int w = COL_W) {
  putText(label, x, y, 1, C_DIM, w);
  putText(value, x, y + 10, 2, col, w);
}

static const char* categoryName(const char* c) {
  static const struct { const char* code; const char* name; } cats[] = {
      {"A1", "Light aircraft"}, {"A2", "Small aircraft"}, {"A3", "Large aircraft"},
      {"A4", "Large (B757)"}, {"A5", "Heavy aircraft"}, {"A6", "High performance"},
      {"A7", "Helicopter"}, {"B1", "Glider"}, {"B2", "Balloon / airship"},
      {"B3", "Parachutist"}, {"B4", "Ultralight"}, {"B6", "Drone"}, {"B7", "Spacecraft"},
      {"C1", "Emergency vehicle"}, {"C2", "Service vehicle"}, {"C3", "Obstacle"}};
  for (auto& k : cats)
    if (!strcmp(c, k.code)) return k.name;
  return c[0] ? c : "-";
}

static const char* sourceName(uint8_t s) {
  switch (s) {
    case SRC_ADSB: return "ADS-B";
    case SRC_MLAT: return "MLAT";
    case SRC_TISB: return "TIS-B";
    case SRC_ADSR: return "ADS-R";
    case SRC_MODES: return "Mode S";
    case SRC_ADSC: return "ADS-C";
    default: return "-";
  }
}

static void fmtDuration(float hours, char* buf, size_t len) {
  int m = (int)roundf(hours * 60);
  if (m < 60) snprintf(buf, len, "%d min", m);
  else snprintf(buf, len, "%dh %02dm", m / 60, m % 60);
}

// Which lookups have finished: folded into the redraw signature.
struct DetailInfo {
  bool live;
  bool haveRoute, haveFrame;
  RouteInfo route;
  AirframeInfo frame;
  PhotoState photo;
};

static void gatherDetail(DetailInfo& d) {
  int idx = findSelected();
  d.live = idx >= 0;
  if (d.live) selCopy = list.ac[idx];
  d.haveRoute = selCopy.callsign[0] && netGetRoute(selCopy.callsign, d.route);
  d.haveFrame = netGetAirframe(selCopy.hex, d.frame);
  d.photo = PHOTO_NONE;
  // Photo lookup starts once adsbdb has answered (its link is the fallback).
  if (d.haveFrame) d.photo = netPhoto(selCopy.hex, d.frame.found ? d.frame.photoUrl : "", nullptr);
}

static uint32_t detailSignature(const DetailInfo& d) {
  uint32_t s = list.version;
  s = s * 31 + detailPage;
  s = s * 31 + d.live;
  s = s * 31 + (d.haveRoute ? 1 + d.route.found + 2 * d.route.error : 0);
  s = s * 31 + (d.haveFrame ? 1 + d.frame.found + 2 * d.frame.error : 0);
  s = s * 31 + d.photo;
  return s;
}

static void drawDetailHeader(const Aircraft& a, const DetailInfo& d) {
  tft.fillRect(0, 0, SCR_W, HDR_H, C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(a.emergency ? TFT_RED : TFT_WHITE, C_BG);
  tft.drawString(a.label(), 8, 4, 4);
  int x = 8 + tft.textWidth(a.label(), 4) + 8;
  if (d.haveRoute && d.route.found && d.route.flight[0] && strcmp(d.route.flight, a.callsign)) {
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString(d.route.flight, x, 11, 2);
  }
  const char* type = a.type[0] ? a.type : (d.haveFrame && d.frame.icaoType[0]) ? d.frame.icaoType : "";
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString(type, SCR_W - 8, 4, 4);

  // Second line: airline (or owner) + tags
  char tags[40] = "";
  if (!d.live) strlcat(tags, "OUT OF RANGE ", sizeof(tags));
  if (a.emergency) strlcat(tags, "EMERGENCY ", sizeof(tags));
  if (a.dbFlags & DBF_MILITARY) strlcat(tags, "MILITARY ", sizeof(tags));
  int tagW = 0;
  if (tags[0]) {
    tags[strlen(tags) - 1] = 0;
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(d.live ? TFT_RED : TFT_ORANGE, C_BG);
    tft.drawString(tags, SCR_W - 8, 34, 1);
    tagW = tft.textWidth(tags, 1) + 8;
  }
  char line[64] = "";
  if (d.haveRoute && d.route.found && d.route.airline[0]) {
    strlcpy(line, d.route.airline, sizeof(line));
    if (d.route.radio[0]) { strlcat(line, " - \"", sizeof(line)); strlcat(line, d.route.radio, sizeof(line)); strlcat(line, "\"", sizeof(line)); }
  } else if (d.haveFrame && d.frame.found && d.frame.owner[0]) {
    strlcpy(line, d.frame.owner, sizeof(line));
  }
  putText(line, 8, 31, 2, C_DIM, SCR_W - 16 - tagW);
  tft.drawFastHLine(8, HDR_H - 2, SCR_W - 16, C_RING);
}

static void drawRouteBlock(const Aircraft& a, const DetailInfo& d) {
  const int y0 = HDR_H, h = 56;
  tft.fillRect(0, y0, SCR_W, h, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_DIM, C_BG);
  if (!ENABLE_ROUTE_LOOKUP || !a.callsign[0]) {
    tft.drawString("No callsign, so no route information", SCR_W / 2, y0 + 26, 2);
    return;
  }
  if (!d.haveRoute) {
    tft.drawString("Looking up route...", SCR_W / 2, y0 + 26, 2);
    return;
  }
  if (!d.route.found) {
    char msg[48];
    if (d.route.error) snprintf(msg, sizeof(msg), "Route lookup failed (%d) - retrying", d.route.code);
    else snprintf(msg, sizeof(msg), "No route known for %s", a.callsign);
    tft.drawString(msg, SCR_W / 2, y0 + 26, 2);
    return;
  }
  const RouteInfo& r = d.route;
  tft.setTextColor(TFT_WHITE, C_BG);
  tft.drawString(r.from.code, 40, y0 + 16, 4);
  tft.drawString(r.to.code, SCR_W - 40, y0 + 16, 4);
  putText(r.from.city[0] ? r.from.city : r.from.name, 40, y0 + 36, 1, C_DIM, 76, MC_DATUM);
  putText(r.to.city[0] ? r.to.city : r.to.name, SCR_W - 40, y0 + 36, 1, C_DIM, 76, MC_DATUM);

  // Progress bar between the airports
  const int bx = 84, bw = SCR_W - 2 * bx, by = y0 + 16;
  bool coords = !isnan(r.from.lat) && !isnan(r.to.lat);
  float flown = 0, togo = 0, total = 0;
  if (coords) {
    float lat, lon;
    currentPos(a, lat, lon);
    flown = geo::distanceNm(r.from.lat, r.from.lon, lat, lon);
    togo = geo::distanceNm(lat, lon, r.to.lat, r.to.lon);
    total = geo::distanceNm(r.from.lat, r.from.lon, r.to.lat, r.to.lon);
  }
  float frac = (flown + togo) > 1 ? flown / (flown + togo) : 0;
  tft.drawFastHLine(bx, by, bw, C_RING_TXT);
  tft.fillCircle(bx, by, 2, C_RING_TXT);
  tft.fillCircle(bx + bw, by, 2, C_RING_TXT);
  if (coords) {
    int px = bx + (int)(frac * bw);
    tft.drawFastHLine(bx, by - 1, px - bx, C_ACCENT);
    tft.drawFastHLine(bx, by, px - bx, C_ACCENT);
    tft.drawFastHLine(bx, by + 1, px - bx, C_ACCENT);
    tft.fillTriangle(px + 6, by, px - 4, by - 5, px - 4, by + 5, TFT_WHITE);

    char buf[48], dur[16];
    // A route far longer than the direct line usually means adsbdb has an
    // outdated route for a reused callsign.
    bool doubtful = flown + togo > total * 1.3f + 150;
    if (doubtful) strcpy(buf, "route may be out of date");
    else if (a.onGround && flown < 5) strcpy(buf, "at departure airport");
    else if (togo < 8 && (a.onGround || (a.hasAlt && a.altFt < 3000))) strcpy(buf, "arriving");
    else if (!isnan(a.gs) && a.gs > 60) {
      fmtDuration(togo / a.gs, dur, sizeof(dur));
      snprintf(buf, sizeof(buf), "%d nm to go, ~%s", (int)roundf(togo), dur);
    } else snprintf(buf, sizeof(buf), "%d nm to go", (int)roundf(togo));
    putText(buf, SCR_W / 2, y0 + 32, 1, doubtful ? TFT_ORANGE : TFT_WHITE, bw + 20, MC_DATUM);
    snprintf(buf, sizeof(buf), "%d%% of %d nm", (int)roundf(frac * 100), (int)roundf(total));
    putText(buf, SCR_W / 2, y0 + 44, 1, C_DIM, bw + 20, MC_DATUM);
  }
}

static void drawPageFlight(const Aircraft& a, const DetailInfo& d) {
  drawRouteBlock(a, d);
  tft.drawFastHLine(8, 107, SCR_W - 16, C_RING);
  char buf[32], b2[16];
  const int c1 = 8, c2 = 112, c3 = 216, r1 = 112, r2 = 146, r3 = 180;

  fmtAlt(a, b2, sizeof(b2), true);
  snprintf(buf, sizeof(buf), "%s%s", b2, a.hasAlt && !a.onGround ? " ft" : "");
  field(c1, r1, "ALTITUDE", buf, altColor(a));
  uint16_t vc = TFT_WHITE;
  if (a.vrateFpm > 300) { snprintf(buf, sizeof(buf), "climb %d", a.vrateFpm); vc = TFT_GREENYELLOW; }
  else if (a.vrateFpm < -300) { snprintf(buf, sizeof(buf), "desc %d", -a.vrateFpm); vc = TFT_ORANGE; }
  else strcpy(buf, a.onGround ? "-" : "level");
  field(c2, r1, "VERTICAL ft/min", buf, vc);
  if (isnan(a.gs)) strcpy(buf, "-");
  else snprintf(buf, sizeof(buf), "%d kt  %d mph", (int)roundf(a.gs), (int)roundf(a.gs * 1.15078f));
  field(c3, r1, "GROUND SPEED", buf);

  if (isnan(a.track)) strcpy(buf, "-");
  else snprintf(buf, sizeof(buf), "%03d %s", (int)roundf(a.track) % 360, geo::compass(a.track));
  field(c1, r2, "HEADING", buf);
  fmtDist(a.distNm, b2, sizeof(b2));
  snprintf(buf, sizeof(buf), "%s nm", b2);
  field(c2, r2, "DISTANCE", buf);
  fmtLook(a, buf, sizeof(buf));
  field(c3, r2, "LOOK", buf, C_ACCENT);

  field(c1, r3, "REGISTRATION", a.reg[0] ? a.reg : "-");
  // Full aircraft name from adsbdb (e.g. "Airbus A320-214"); the type code
  // (e.g. A20N) until that arrives or if it isn't known.
  char name[64];
  if (d.haveFrame && d.frame.found && (d.frame.maker[0] || d.frame.model[0]))
    snprintf(name, sizeof(name), "%s %s", d.frame.maker, d.frame.model);
  else
    snprintf(name, sizeof(name), "%s%s", a.type[0] ? a.type : "-",
             !d.haveFrame && a.type[0] ? "  (looking up...)" : "");
  field(c2, r3, "AIRCRAFT", name, C_ACCENT, SCR_W - 8 - c2);
}

static void drawLastHeard(const Aircraft& a, int x, int y) {
  float s = a.seenPos + (millis() - a.fetchedMs) / 1000.0f;
  char buf[24];
  if (s < 60) snprintf(buf, sizeof(buf), "%ds ago", (int)s);
  else snprintf(buf, sizeof(buf), "%dm %02ds ago", (int)s / 60, (int)s % 60);
  field(x, y, "LAST HEARD", buf, s > 30 ? TFT_ORANGE : TFT_WHITE);
}

static const int DATA_C1 = 8, DATA_C2 = 112, DATA_C3 = 216, DATA_R4 = 170;

static void drawPageData(const Aircraft& a) {
  char buf[32];
  const int c1 = DATA_C1, c2 = DATA_C2, c3 = DATA_C3, r1 = 56, r2 = 94, r3 = 132, r4 = DATA_R4;

  if (a.ias >= 0) snprintf(buf, sizeof(buf), "%d kt", a.ias); else strcpy(buf, "-");
  field(c1, r1, "AIRSPEED (IAS)", buf);
  if (a.tas >= 0) snprintf(buf, sizeof(buf), "%d kt", a.tas); else strcpy(buf, "-");
  field(c2, r1, "TRUE AIRSPEED", buf);
  if (a.mach1000) snprintf(buf, sizeof(buf), "%.3f", a.mach1000 / 1000.0f); else strcpy(buf, "-");
  field(c3, r1, "MACH", buf);

  if (a.altGeomFt != INT32_MIN) snprintf(buf, sizeof(buf), "%ld ft", (long)a.altGeomFt); else strcpy(buf, "-");
  field(c1, r2, "GPS ALTITUDE", buf);
  if (a.selAltFt != INT32_MIN) snprintf(buf, sizeof(buf), "%ld ft", (long)a.selAltFt); else strcpy(buf, "-");
  field(c2, r2, "AUTOPILOT ALT", buf, C_ACCENT);
  if (a.selHdg >= 0) snprintf(buf, sizeof(buf), "%03d", a.selHdg); else strcpy(buf, "-");
  field(c3, r2, "AUTOPILOT HDG", buf, C_ACCENT);

  if (a.windDir >= 0) snprintf(buf, sizeof(buf), "%03d at %d kt", a.windDir, a.windKt); else strcpy(buf, "-");
  field(c1, r3, "WIND", buf);
  if (a.oatC != INT8_MIN) snprintf(buf, sizeof(buf), "%d C / %d F", a.oatC, (int)roundf(a.oatC * 1.8f + 32));
  else strcpy(buf, "-");
  field(c2, r3, "OUTSIDE AIR", buf);
  buf[0] = 0;
  static const struct { uint8_t bit; const char* name; } modes[] = {
      {NAV_AUTOPILOT, "AP"}, {NAV_ALTHOLD, "ALT"}, {NAV_VNAV, "VNAV"},
      {NAV_LNAV, "LNAV"}, {NAV_APPROACH, "APPR"}, {NAV_TCAS, "TCAS"}};
  for (auto& m : modes)
    if (a.navModes & m.bit) { if (buf[0]) strlcat(buf, " ", sizeof(buf)); strlcat(buf, m.name, sizeof(buf)); }
  field(c3, r3, "AUTOPILOT MODES", buf[0] ? buf : "-", C_ACCENT);

  field(c1, r4, "SQUAWK", a.squawk[0] ? a.squawk : "-", a.emergency ? TFT_RED : TFT_WHITE);
  if (a.rssi) snprintf(buf, sizeof(buf), "%s %d dB", sourceName(a.source), a.rssi);
  else snprintf(buf, sizeof(buf), "%s", sourceName(a.source));
  field(c2, r4, "SOURCE, SIGNAL", buf);
  drawLastHeard(a, c3, r4);

  putText("Values only appear if the aircraft broadcasts them.", 8, 202, 1, C_DIM, SCR_W - 16);
}

static void drawPageAircraft(const Aircraft& a, const DetailInfo& d) {
  const AirframeInfo* f = d.haveFrame && d.frame.found ? &d.frame : nullptr;
  const int rx = PH_X + PH_W + 10, rw = SCR_W - rx - 8;
  char buf[64];

  // Photo
  if (!photoDrawn || detailClear) {
    tft.drawRect(PH_X - 1, PH_Y - 1, PH_W + 2, PH_H + 2, C_RING);
    PhotoState ps = d.photo;
    if (ps == PHOTO_READY) {
      netPhoto(a.hex, f ? f->photoUrl : "", drawPhoto);
      photoDrawn = true;
    } else {
      tft.fillRect(PH_X, PH_Y, PH_W, PH_H, C_BG);
      char msg[32];
      int code = 0;
      if (ps == PHOTO_FAILED) netPhoto(a.hex, f ? f->photoUrl : "", nullptr, &code);
      if (!d.haveFrame || ps == PHOTO_LOADING) strcpy(msg, "Loading photo...");
      else if (ps == PHOTO_FAILED) {
        switch (code) {
          case PHOTO_ERR_LOW_MEMORY: strcpy(msg, "Skipped: low memory"); break;
          case PHOTO_ERR_NO_MEMORY: strcpy(msg, "Out of memory"); break;
          case PHOTO_ERR_TOO_BIG: strcpy(msg, "Photo too big"); break;
          case PHOTO_ERR_CUT_OFF: strcpy(msg, "Download cut off"); break;
          case PHOTO_ERR_NOT_JPEG: strcpy(msg, "Not a usable JPEG"); break;
          case PHOTO_ERR_PROGRESSIVE: strcpy(msg, "Format not supported"); break;
          default: snprintf(msg, sizeof(msg), "Photo failed (%d)", code);
        }
      }
      else strcpy(msg, "No photo on file");
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(C_DIM, C_BG);
      tft.drawString(msg, PH_X + PH_W / 2, PH_Y + PH_H / 2, 2);
    }
  }

  // Right column
  putText("REGISTRATION", rx, PH_Y, 1, C_DIM, rw);
  putText(a.reg[0] ? a.reg : "-", rx, PH_Y + 10, 4, TFT_WHITE, rw);
  putText("MANUFACTURER", rx, PH_Y + 38, 1, C_DIM, rw);
  putText(f && f->maker[0] ? f->maker : "-", rx, PH_Y + 48, 2, TFT_WHITE, rw);
  putText("MODEL", rx, PH_Y + 70, 1, C_DIM, rw);
  snprintf(buf, sizeof(buf), "%s", f && f->model[0] ? f->model : a.type[0] ? a.type : "-");
  putText(buf, rx, PH_Y + 80, 2, C_ACCENT, rw);
  if (d.photo == PHOTO_READY) {
    char by[32];
    netPhoto(a.hex, "", nullptr, nullptr, by, sizeof(by));
    snprintf(buf, sizeof(buf), "Photo%s%s", by[0] ? ": " : "", by);
    putText(buf, rx, PH_Y + 98, 1, C_DIM, rw);
    putText("airport-data.com", rx, PH_Y + 108, 1, C_DIM, rw);
  } else {
    putText("", rx, PH_Y + 98, 1, C_DIM, rw);
    putText("", rx, PH_Y + 108, 1, C_DIM, rw);
  }

  // Rows under the photo
  const char* owner = f && f->owner[0] ? f->owner : "-";
  field(8, 162, "OWNER / OPERATOR", owner, TFT_WHITE, 200);
  field(216, 162, "COUNTRY", f && f->country[0] ? f->country : "-", TFT_WHITE, 96);

  strlcpy(buf, categoryName(a.category), sizeof(buf));
  if (a.dbFlags & DBF_MILITARY) strlcat(buf, ", military", sizeof(buf));
  if (a.dbFlags & DBF_PIA) strlcat(buf, ", privacy ICAO", sizeof(buf));
  if (a.dbFlags & DBF_LADD) strlcat(buf, ", LADD", sizeof(buf));
  field(8, 188, "CATEGORY", buf, (a.dbFlags & DBF_MILITARY) ? TFT_ORANGE : TFT_WHITE, 200);
  field(216, 188, "ICAO HEX", a.hex, TFT_WHITE, 96);

  if (!d.haveFrame) return;
  if (!f) {
    tft.setTextDatum(TL_DATUM);
    char msg[40];
    if (d.frame.error) snprintf(msg, sizeof(msg), "Lookup failed (%d), retrying", d.frame.code);
    else strcpy(msg, "Not in the aircraft database");
    putText(msg, rx, PH_Y + 118, 1, C_DIM, rw);
  }
}

static void drawDetailBar() {
  char page[16];
  snprintf(page, sizeof(page), "PAGE %d/%d", detailPage + 1, (int)P_COUNT);
  button(0, BAR_Y, DB_W, BAR_H, "BACK");
  button(DB_W, BAR_Y, DB_W, BAR_H, page, C_ACCENT);
  button(DB_W * 2, BAR_Y, DB_W, BAR_H, "< PREV");
  button(DB_W * 3, BAR_Y, SCR_W - DB_W * 3, BAR_H, "NEXT >");
}

static void drawDetail() {
  DetailInfo d;
  gatherDetail(d);
  uint32_t sig = detailSignature(d);
  if (!detailClear && sig == detailSig) {
    // Nothing new: just tick the "last heard" clock once a second.
    if (detailPage == P_DATA && millis() - lastHeardDrawn >= 1000) {
      lastHeardDrawn = millis();
      drawLastHeard(selCopy, DATA_C3, DATA_R4);
    }
    return;
  }
  if (detailClear) {
    tft.fillScreen(C_BG);
    drawDetailBar();
    photoDrawn = false;
  }
  const Aircraft& a = selCopy;
  drawDetailHeader(a, d);
  switch (detailPage) {
    case P_FLIGHT: drawPageFlight(a, d); break;
    case P_DATA: drawPageData(a); break;
    case P_AIRCRAFT:
      if (d.photo != PHOTO_READY) photoDrawn = false;  // placeholder may need updating
      drawPageAircraft(a, d);
      break;
  }
  detailClear = false;
  detailSig = sig;
  lastHeardDrawn = millis();
}

static void detailTap(int x, int y) {
  if (y < BAR_Y) {  // tap the page itself: next page
    if (y >= HDR_H) { detailPage = (detailPage + 1) % P_COUNT; detailClear = true; }
    return;
  }
  if (x < DB_W) {
    view = detailBack;
    viewDirty = true;
    return;
  }
  if (x < DB_W * 2) {
    detailPage = (detailPage + 1) % P_COUNT;
    detailClear = true;
    return;
  }
  if (!list.count) return;
  int i = findSelected();
  if (x < DB_W * 3) i = (i <= 0) ? list.count - 1 : i - 1;
  else i = (i < 0 || i + 1 >= list.count) ? 0 : i + 1;
  View back = detailBack;
  select(list.ac[i]);
  detailBack = back;
}

// ---------------------------------------------------------------------------
// Night clock
// ---------------------------------------------------------------------------
static bool isNightNow() {
  struct tm t;
  if (!getLocalTime(&t, 0)) return false;  // clock not set yet
  int h = t.tm_hour, f = settings.clockFrom, to = settings.clockTo;
  if (f == to) return false;
  return f < to ? (h >= f && h < to) : (h >= f || h < to);
}

static bool clockWanted() {
  if (!settings.clockMode || (int32_t)(millis() - clockWakeUntil) < 0) return false;
  clockNight = (settings.clockMode & 1) && isNightNow();
  bool empty = (settings.clockMode & 2) && millis() - lastPlaneMs > CLOCK_EMPTY_MIN * 60000UL;
  return clockNight || empty;
}

static void drawClock(bool full) {
  if (full) tft.fillScreen(C_BG);
  const uint16_t col = clockNight ? scale565(C_ACCENT, 0.55f) : C_ACCENT;
  const uint16_t dim = clockNight ? scale565(C_DIM, 0.7f) : C_DIM;
  struct tm t;
  bool ok = getLocalTime(&t, 0);
  char hm[8], buf[64];
  if (!ok) strcpy(hm, "--:--");
  else if (settings.clock12h) snprintf(hm, sizeof(hm), "%d:%02d", t.tm_hour % 12 ? t.tm_hour % 12 : 12, t.tm_min);
  else snprintf(hm, sizeof(hm), "%02d:%02d", t.tm_hour, t.tm_min);

  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(col, C_BG);
  tft.setTextPadding(SCR_W - 40);
  tft.drawString(hm, SCR_W / 2 - (settings.clock12h ? 14 : 0), 76, 8);
  tft.setTextPadding(0);
  if (settings.clock12h) {
    int w = tft.textWidth(hm, 8);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(col, C_BG);
    tft.drawString(ok && t.tm_hour >= 12 ? "PM" : "AM", SCR_W / 2 - 14 + w / 2 + 6, 48, 4);
  }

  if (ok) strftime(buf, sizeof(buf), "%A %e %B", &t);
  else strcpy(buf, "Setting the clock...");
  putText(buf, SCR_W / 2, 140, 4, dim, SCR_W - 16, MC_DATUM);

  // Planes summary
  int airborne = 0;
  for (int i = 0; i < list.count; i++) airborne += !list.ac[i].onGround;
  if (airborne == 1) strcpy(buf, "1 plane nearby");
  else snprintf(buf, sizeof(buf), "%d planes nearby", airborne);
  putText(buf, SCR_W / 2, 176, 2, dim, SCR_W - 16, MC_DATUM);
  buf[0] = 0;
  for (int i = 0; i < list.count; i++) {
    const Aircraft& a = list.ac[i];
    if (a.onGround) continue;
    char alt[16], d[8];
    fmtAlt(a, alt, sizeof(alt), true);
    fmtDist(a.distNm, d, sizeof(d));
    snprintf(buf, sizeof(buf), "Nearest: %s, %s nm %s, %s ft", a.label(), d, geo::compass(a.bearing), alt);
    break;
  }
  putText(buf, SCR_W / 2, 196, 2, dim, SCR_W - 16, MC_DATUM);

  // Alert, if any
  char l1[48], l2[64];
  if (alertText(l1, sizeof(l1), l2, sizeof(l2))) {
    uint16_t bg = alertColor(alert.kind);
    tft.fillRect(0, 214, SCR_W, 26, bg);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(TFT_WHITE, bg);
    tft.drawString(l1, 6, 227, 2);
  } else {
    tft.fillRect(0, 214, SCR_W, 26, C_BG);
  }
}

static void clockTap() {
  clockWakeUntil = millis() + CLOCK_WAKE_SEC * 1000UL;
  view = V_RADAR;
  viewDirty = true;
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
    if (settings.clockMode) clockWakeUntil = millis() + CLOCK_WAKE_SEC * 1000UL;  // still using it
    View before = view;
    switch (view) {
      case V_RADAR: radarTap(x, y); break;
      case V_LIST: listTap(x, y); break;
      case V_DETAIL: detailTap(x, y); break;
      case V_CLOCK: clockTap(); return;
    }
    if (view == V_DETAIL && before != V_DETAIL) {
      detailBack = before;
      detailPage = P_FLIGHT;  // always open on the first page
    }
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
  analogSetPinAttenuation(PIN_LDR, ADC_0db);  // the light sensor's voltage is small
  ldrAvg = -1;
  updateBacklight();

  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(true);
  TJpgDec.setCallback(jpegBlock);

  touchSpi.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSpi);
  ts.setRotation(1);

  stripA.setColorDepth(16);
  stripB.setColorDepth(16);
  stripsOk = stripA.createSprite(RADAR, STRIP_H) && stripB.createSprite(RADAR, STRIP_H);
  if (stripsOk) {
    dmaOk = tft.initDMA();
    Serial.printf("[ui] radar: 16-bit strips, DMA %s\n", dmaOk ? "on" : "off");
  } else {
    stripA.deleteSprite();
    stripB.deleteSprite();
    Serial.println("[ui] sprite alloc failed, using direct drawing");
  }

  lastPlaneMs = millis();  // don't start in "empty sky" mode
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
  updateBacklight();
  if (longShown) return;  // keep the setup message visible until release
  if (infoUntil) {
    if ((int32_t)(millis() - infoUntil) < 0) return;
    infoUntil = 0;
    viewDirty = true;
  }

  bool fresh = netGetAircraft(list);
  if (fresh) {
    updateTrails();
    autoZoomUpdate();
    if (list.count) lastPlaneMs = millis();
  }
  if (fresh && listScroll >= list.count) listScroll = 0;
  checkAlerts();
  updateLed();
  updateBacklight();

  // Night clock: switch to it / back once a second
  static uint32_t lastClockCheck = 0;
  if (millis() - lastClockCheck >= 1000) {
    lastClockCheck = millis();
    bool want = clockWanted();
    if (want && view != V_CLOCK) { view = V_CLOCK; viewDirty = true; }
    else if (!want && view == V_CLOCK) { view = V_RADAR; viewDirty = true; }
  }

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
      if (now - lastFrame >= (stripsOk ? 30 : 1000)) {
        lastFrame = now;
        stripsOk ? drawRadarStrips() : drawRadarFallback();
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

    case V_DETAIL:
      if (viewDirty) {
        viewDirty = false;
        detailClear = true;
      }
      if (detailClear || now - lastPanel >= 200) {  // poll lookups ~5x/s
        lastPanel = now;
        drawDetail();
      }
      break;

    case V_CLOCK:
      if (viewDirty || now - lastPanel >= 1000) {
        drawClock(viewDirty);
        viewDirty = false;
        lastPanel = now;
      }
      break;
  }
}

void uiMapReady(bool ok) { mapReady = ok; }
