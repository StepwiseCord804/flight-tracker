// Keychain screen for the Waveshare ESP32-S3-Touch-AMOLED-1.8 (368 x 448).
// Two views: a radar where the nearest planes each get their own colour, and
// (tap anywhere) a list of those planes' routes in the same colours.
// Everything is drawn into a full-screen frame in PSRAM, then sent to the
// AMOLED in one go, so nothing flickers.
#ifdef BOARD_AMOLED18
#include "ui.h"
#include "amoled.h"
#include "core.h"
#include "map.h"
#include "net.h"
#include "openwifi.h"
#include "power.h"
#include "sound.h"
#include "settings.h"
#include <TFT_eSPI.h>
#include <WiFi.h>

static const int W = AMOLED_W, H = AMOLED_H;
// The panel has rounded corners: keep text out of them (centred top/bottom
// lines, rows inset from the sides).
static const int RCX = W / 2, RCY = 228, RR = 170;  // radar circle
static const int SIDE = 22;                         // side margin for list rows

static const uint16_t C_BG = TFT_BLACK;
static const uint16_t C_RING = 0x0200;
static const uint16_t C_RING_TXT = 0x03E0;
static const uint16_t C_DIM = 0x7BEF;
static const uint16_t C_COAST = 0x2A6F;
static const uint16_t C_RUNWAY = 0x7BCF;
static const uint16_t C_AIRPORT = 0x8C71;

// TFT_eSPI is only used to draw into memory; the AMOLED gets the pixels.
static TFT_eSPI noDisplay;
static TFT_eSprite cv(&noDisplay);
static bool cvOk = false;

static void present() {
  if (cvOk) amoledPush((const uint16_t*)cv.getPointer(), 0, 0, W, H);
}

// ---------------------------------------------------------------------------
// Colour per plane: the nearest COLOURS airborne planes each keep a colour for
// as long as they stay among the nearest, so colours don't shuffle around.
// ---------------------------------------------------------------------------
static const int COLOURS = 8;
static const uint16_t PALETTE[COLOURS] = {
    0xF800,  // red
    0xFD20,  // orange
    0xFFE0,  // yellow
    0x07E0,  // green
    0x07FF,  // cyan
    0x3D9F,  // blue
    0xB81F,  // purple
    0xFB56,  // pink
};
static char slotHex[COLOURS][7];

static void updateSlots() {
  // The nearest airborne planes (list is nearest first)
  int nearest[COLOURS], n = 0;
  for (int i = 0; i < list.count && n < COLOURS; i++)
    if (!list.ac[i].onGround) nearest[n++] = i;
  // Free slots whose plane is no longer among them
  for (auto& s : slotHex) {
    bool keep = false;
    for (int k = 0; k < n && !keep; k++) keep = !strcmp(s, list.ac[nearest[k]].hex);
    if (!keep) s[0] = 0;
  }
  // Give the newcomers a free slot
  for (int k = 0; k < n; k++) {
    const char* hex = list.ac[nearest[k]].hex;
    bool has = false;
    for (auto& s : slotHex) has = has || !strcmp(s, hex);
    if (has) continue;
    for (auto& s : slotHex)
      if (!s[0]) { strlcpy(s, hex, sizeof(s)); break; }
  }
}

static int slotOf(const char* hex) {
  for (int s = 0; s < COLOURS; s++)
    if (slotHex[s][0] && !strcmp(slotHex[s], hex)) return s;
  return -1;
}

// ---------------------------------------------------------------------------
// Radar
// ---------------------------------------------------------------------------
static bool toScreenNm(float dx, float dy, int& x, int& y) {
  float k = RR / rangeNm();
  x = RCX + (int)roundf(dx * k);
  y = RCY - (int)roundf(dy * k);
  return (dx * dx + dy * dy) * k * k <= (float)(RR + 2) * (RR + 2);
}

static bool toScreen(float lat, float lon, int& x, int& y) {
  float dx, dy;
  offsetNm(lat, lon, dx, dy);
  return toScreenNm(dx, dy, x, y);
}

static void drawMap() {
  if (!mapReady) return;
  const float k = RR / rangeNm(), lim2 = (float)RR * RR;
  float xs[32], ys[32];
  for (int i = 0; i < mapCoastChunks(); i++) {
    int n = mapCoastPoints(i, xs, ys, 32);
    int px = 0, py = 0;
    bool pin = false;
    for (int j = 0; j < n; j++) {
      float fx = xs[j] * k, fy = ys[j] * k;
      bool in = fx * fx + fy * fy <= lim2;
      int x = RCX + (int)fx, y = RCY - (int)fy;
      if (j && in && pin) cv.drawLine(px, py, x, y, C_COAST);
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
    int ax = RCX + (int)x1, ay = RCY - (int)y1, bx = RCX + (int)x2, by = RCY - (int)y2;
    for (int o = -1; o <= 1; o++) {  // 3 px wide
      if (abs(bx - ax) > abs(by - ay)) cv.drawLine(ax, ay + o, bx, by + o, C_RUNWAY);
      else cv.drawLine(ax + o, ay, bx + o, by, C_RUNWAY);
    }
  }
  cv.setTextDatum(TL_DATUM);
  cv.setTextColor(C_AIRPORT);
  for (int i = 0; i < mapAirports(); i++) {
    float x, y;
    char code[5];
    uint8_t kind;
    mapAirport(i, x, y, code, kind);
    if (kind != 1 && rangeNm() > 20) continue;
    x *= k;
    y *= k;
    if (x * x + y * y > lim2) continue;
    cv.drawString(code, RCX + (int)x + 6, RCY - (int)y + 4, 2);
  }
}

// Sweep: one turn every SWEEP_SECONDS. Each plane is brightest just after the
// sweep passes it, with a ring that grows and fades ("ping").
static const uint32_t SWEEP_MS = SWEEP_SECONDS * 1000UL;
static const float PING_DEG = 40;  // how long the ring lasts, in degrees of sweep

static float sweepDeg() { return (millis() % SWEEP_MS) * 360.0f / SWEEP_MS; }

// Degrees the sweep has moved past screen point x,y (0 = just now).
static float sincePass(int x, int y, float sweep) {
  float brg = atan2f(x - RCX, RCY - y) * geo::RAD2DEG;
  return fmodf(sweep - brg + 720.0f, 360.0f);
}

static float glowFor(float since) {
  float d = 1.0f - since / 360.0f;
  return 0.55f + 0.45f * d * d * d;
}

static void drawPing(int x, int y, float since, uint16_t col, float size) {
  if (since >= PING_DEG) return;
  float f = since / PING_DEG;  // 0 -> 1
  int r = (int)(size * (6 + 16 * f));
  uint16_t c = scale565(col, 1.0f - f);
  cv.drawCircle(x, y, r, c);
  cv.drawCircle(x, y, r + 1, c);
}

static void drawSweep(float sweep) {
  float a = sweep * geo::DEG2RAD, s = sinf(a), c = -cosf(a);
  uint16_t col = rgb565(40, 200, 90);
  int ex = RCX + s * RR, ey = RCY + c * RR;
  cv.drawLine(RCX, RCY, ex, ey, col);
  // second line one pixel across so it reads on the dense AMOLED
  int ox = fabsf(c) > fabsf(s) ? 1 : 0, oy = 1 - ox;
  cv.drawLine(RCX + ox, RCY + oy, ex + ox, ey + oy, scale565(col, 0.6f));
}

static void drawPlane(int x, int y, float trk, uint16_t col, float scale) {
  if (isnan(trk)) {
    cv.fillCircle(x, y, 4 * scale, col);
    return;
  }
  float t = trk * geo::DEG2RAD;
  float sx = sinf(t), cy = -cosf(t), px = -cy, py = sx;
  float L = 11 * scale, B = 6 * scale, Wd = 6.5f * scale;
  int nx = x + sx * L, ny = y + cy * L;
  int lx = x - sx * B + px * Wd, ly = y - cy * B + py * Wd;
  int rx = x - sx * B - px * Wd, ry = y - cy * B - py * Wd;
  int bx = x - sx * 2 * scale, by = y - cy * 2 * scale;
  cv.fillTriangle(nx, ny, lx, ly, bx, by, col);
  cv.fillTriangle(nx, ny, rx, ry, bx, by, col);
}

static void putText(const char* text, int x, int y, int font, uint16_t col, int maxW, uint8_t datum = TL_DATUM) {
  char buf[64];
  strlcpy(buf, text, sizeof(buf));
  int n = strlen(buf);
  while (n > 2 && cv.textWidth(buf, font) > maxW) {
    buf[--n] = 0;
    buf[n - 1] = '.';
    buf[n - 2] = '.';
  }
  cv.setTextDatum(datum);
  cv.setTextColor(col);
  cv.drawString(buf, x, y, font);
}

// Battery, refreshed every few seconds (I2C reads)
static int battPct = -1;
static bool battCharging = false, battUsb = false;

static void readBattery() {
  static uint32_t last = 0;
  if (last && millis() - last < 5000) return;
  last = millis();
  battPct = powerBatteryPercent();
  battCharging = powerCharging();
  battUsb = powerOnUsb();
}

// Battery icon + percentage and a speaker icon, centred at (cx, y)
static void drawBatteryLine(int cx, int y) {
  char pct[8];
  if (battPct >= 0) snprintf(pct, sizeof(pct), "%d%%", battPct);
  else strcpy(pct, "USB");
  uint16_t col = battPct < 0 ? C_DIM : battCharging ? 0x07FF : battPct > 50 ? 0x07E0 : battPct > 20 ? 0xFFE0 : 0xF800;
  int tw = cv.textWidth(pct, 2);
  int total = 26 + 6 + tw + 14 + 16;  // battery, gap, text, gap, speaker
  int x = cx - total / 2;
  // battery body + tip
  cv.drawRect(x, y, 24, 13, col);
  cv.fillRect(x + 24, y + 4, 2, 5, col);
  if (battPct >= 0) cv.fillRect(x + 2, y + 2, max(1, 20 * battPct / 100), 9, col);
  if (battCharging) {  // a "+" on the battery while charging
    cv.fillRect(x + 7, y + 6, 10, 2, C_BG);
    cv.fillRect(x + 11, y + 2, 2, 9, C_BG);
  }
  cv.setTextDatum(TL_DATUM);
  cv.setTextColor(col);
  cv.drawString(pct, x + 32, y - 1, 2);
  // speaker: box + cone, crossed out when sound is off
  int sx = x + 32 + tw + 14;
  uint16_t sc = soundEnabled() ? TFT_WHITE : C_DIM;
  cv.fillRect(sx, y + 4, 4, 5, sc);
  cv.fillTriangle(sx + 4, y + 6, sx + 10, y, sx + 10, y + 12, sc);
  if (!soundEnabled()) cv.drawLine(sx - 1, y + 13, sx + 13, y - 1, 0xF800);
}

static void statusLine(char* buf, size_t len, uint16_t& col) {
  if (WiFi.status() != WL_CONNECTED) {
    openWifiStatus(buf, len);
    col = TFT_YELLOW;
    return;
  }
  statusText(buf, len, col);
}

static void drawRadar() {
  cv.fillSprite(C_BG);
  char buf[48];

  // Battery, status and counts, centred at the top (clear of the rounded corners)
  drawBatteryLine(W / 2, 5);
  uint16_t col;
  statusLine(buf, sizeof(buf), col);
  putText(buf, W / 2, 22, 2, col, 250, TC_DATUM);
  char net[40];
  openWifiStatus(net, sizeof(net));
  if (WiFi.status() == WL_CONNECTED) snprintf(buf, sizeof(buf), "%u planes  -  %s", list.count, net);
  else snprintf(buf, sizeof(buf), "%u planes", list.count);
  putText(buf, W / 2, 40, 1, C_DIM, 280, TC_DATUM);

  drawMap();
  const float sweep = sweepDeg();

  // Rings, crosshair, range labels
  for (int i = 1; i <= 3; i++) cv.drawCircle(RCX, RCY, RR * i / 3, i == 3 ? 0x0360 : C_RING);
  cv.drawFastHLine(RCX - RR, RCY, RR * 2, C_RING);
  cv.drawFastVLine(RCX, RCY - RR, RR * 2, C_RING);
  cv.setTextColor(C_RING_TXT);
  cv.setTextDatum(TL_DATUM);
  for (int i = 1; i <= 3; i++) {
    float nm = rangeNm() * i / 3;
    if (nm < 10 && fmodf(nm, 1) > 0.05f) snprintf(buf, sizeof(buf), "%.1f", nm);
    else snprintf(buf, sizeof(buf), "%d", (int)roundf(nm));
    int r = RR * i / 3;
    cv.drawString(buf, RCX + r * 0.707f + 3, RCY + r * 0.707f - 3, 2);
  }
  cv.setTextDatum(MC_DATUM);
  cv.drawString("N", RCX, RCY - RR + 10, 2);

  drawSweep(sweep);

  if (!mapReady && WiFi.status() == WL_CONNECTED) {
    cv.setTextColor(C_DIM);
    cv.drawString("Finding where you are...", RCX, RCY + 40, 2);
  }

  // Grey dots for the planes without a colour, coloured planes on top
  int sx[MAX_AIRCRAFT], sy[MAX_AIRCRAFT];
  bool on[MAX_AIRCRAFT];
  for (int i = 0; i < list.count; i++) {
    float lat, lon;
    currentPos(list.ac[i], lat, lon);
    on[i] = toScreen(lat, lon, sx[i], sy[i]);
    if (on[i] && slotOf(list.ac[i].hex) < 0) {
      float since = sincePass(sx[i], sy[i], sweep);
      drawPing(sx[i], sy[i], since, C_DIM, 0.6f);
      cv.fillCircle(sx[i], sy[i], 3, scale565(COL_LIGHTGREY, glowFor(since) * 0.6f));
    }
  }
  for (int i = list.count - 1; i >= 0; i--) {
    int s = slotOf(list.ac[i].hex);
    if (s < 0) continue;
    const Aircraft& a = list.ac[i];
    uint16_t c = PALETTE[s];
    // trail
    if (trailOf[i] >= 0) {
      const Trail& t = trails[trailOf[i]];
      int px = 0, py = 0;
      bool pin = false;
      for (int k = 0; k < t.n; k++) {
        int x, y;
        bool in = toScreenNm(t.x[k] / 100.0f, t.y[k] / 100.0f, x, y);
        if (k && in && pin) cv.drawLine(px, py, x, y, scale565(c, 0.2f + 0.35f * k / t.n));
        px = x;
        py = y;
        pin = in;
      }
      if (pin && on[i]) cv.drawLine(px, py, sx[i], sy[i], scale565(c, 0.55f));
    }
    if (!on[i]) continue;
    // 1-minute speed vector
    if (!isnan(a.gs) && !isnan(a.track)) {
      float len = (a.gs / 60.0f) * RR / rangeNm(), tr = a.track * geo::DEG2RAD;
      if (len > 3) cv.drawLine(sx[i], sy[i], sx[i] + sinf(tr) * len, sy[i] - cosf(tr) * len, scale565(c, 0.5f));
    }
    float since = sincePass(sx[i], sy[i], sweep);
    drawPing(sx[i], sy[i], since, c, 1.0f);
    drawPlane(sx[i], sy[i], a.track, scale565(c, glowFor(since)), 1.0f);
    cv.setTextDatum(TL_DATUM);
    cv.setTextColor(c);
    cv.drawString(a.label(), sx[i] + 10, sy[i] - 18, 2);
  }

  // Home
  cv.drawFastHLine(RCX - 6, RCY, 13, TFT_WHITE);
  cv.drawFastVLine(RCX, RCY - 6, 13, TFT_WHITE);
  cv.drawCircle(RCX, RCY, 3, TFT_WHITE);

  // Bottom line, centred
  snprintf(buf, sizeof(buf), "%d nm  -  tap for routes", (int)rangeNm());
  putText(buf, W / 2, H - 14, 2, C_DIM, 260, BC_DATUM);
}

// ---------------------------------------------------------------------------
// Route list: one row per coloured plane, nearest first
// ---------------------------------------------------------------------------

static void drawList() {
  cv.fillSprite(C_BG);
  char buf[64], alt[16];
  cv.setTextDatum(TC_DATUM);
  cv.setTextColor(TFT_WHITE);
  cv.drawString("Routes", W / 2, 14, 4);
  uint16_t col;
  statusLine(buf, sizeof(buf), col);
  if (WiFi.status() != WL_CONNECTED || col != C_DIM) putText(buf, W / 2, 40, 2, col, 260, TC_DATUM);

  int row = 0;
  const int top = 60, rowH = 44;  // 8 rows end at 412, above the footer
  for (int i = 0; i < list.count && row < COLOURS; i++) {
    int s = slotOf(list.ac[i].hex);
    if (s < 0) continue;
    const Aircraft& a = list.ac[i];
    int y = top + row * rowH;
    uint16_t c = PALETTE[s];
    cv.fillCircle(SIDE + 6, y + 13, 8, c);

    // Line 1: callsign, then the route on the right
    putText(a.label(), SIDE + 20, y, 4, c, 120);
    float lat, lon;
    currentPos(a, lat, lon);
    RouteInfo r;
    bool have = a.callsign[0] && netGetRoute(a.callsign, r, lat, lon, a.track);
    const char* detail = "";
    if (!a.callsign[0]) {
      putText("no callsign", W - SIDE, y + 5, 2, C_DIM, 170, TR_DATUM);
    } else if (!have) {
      putText("looking up...", W - SIDE, y + 5, 2, C_DIM, 170, TR_DATUM);
    } else if (!r.found) {
      putText(r.error ? "lookup failed" : "route unknown", W - SIDE, y + 5, 2, C_DIM, 170, TR_DATUM);
    } else {
      // "LHR > DOH" with a drawn arrow (the fonts have no arrow character)
      uint16_t rc = r.plausible ? TFT_WHITE : TFT_ORANGE;
      int wTo = cv.textWidth(r.to.code, 4), wFrom = cv.textWidth(r.from.code, 4);
      int xr = W - SIDE;
      putText(r.to.code, xr, y, 4, rc, 80, TR_DATUM);
      int ax = xr - wTo - 26;
      cv.fillTriangle(ax + 14, y + 12, ax + 4, y + 6, ax + 4, y + 18, rc);
      cv.drawFastHLine(ax - 2, y + 12, 8, rc);
      putText(r.from.code, ax - 6, y, 4, rc, 80, TR_DATUM);
      (void)wFrom;
      snprintf(buf, sizeof(buf), "%s - %s", r.from.city, r.to.city);
      detail = buf;
      if (!r.plausible) detail = "route may be wrong for this flight";
    }

    // Line 2: cities (or a note), type and altitude
    fmtAlt(a, alt, sizeof(alt), true);
    char line2[96];
    snprintf(line2, sizeof(line2), "%s%s%s  %s ft", detail, detail[0] ? "  " : "", a.type, alt);
    putText(line2, SIDE + 20, y + 26, 2, C_DIM, W - 2 * SIDE - 20);
    row++;
  }
  if (!row) {
    cv.setTextDatum(MC_DATUM);
    cv.setTextColor(C_DIM);
    cv.drawString(list.count ? "Only ground traffic nearby" : "No planes yet", W / 2, H / 2, 4);
  }
  cv.setTextDatum(BC_DATUM);
  cv.setTextColor(C_DIM);
  cv.drawString("tap for radar", W / 2, H - 14, 2);
}

// ---------------------------------------------------------------------------
// Touch: a tap switches between radar and routes; holding for a second (or
// the PWR button) turns the ping sounds on/off. The screen sleeps after
// KEYCHAIN_SCREEN_OFF_SEC without a touch; the radar keeps running (and
// pinging) and the next touch only wakes it.
// ---------------------------------------------------------------------------
enum View { V_RADAR, V_LIST };
static View view = V_RADAR;
static uint32_t listSince = 0;
static bool touchDown = false;
static uint32_t lastActivity = 0;
static bool screenOn = true;
static uint32_t toastUntil = 0;
static char toast[24] = "";

bool uiIsTouched() {
  int x, y;
  return amoledTouch(x, y);
}

static void wake() {
  lastActivity = millis();
  if (screenOn) return;
  amoledSleep(false);
  amoledBrightness(KEYCHAIN_BRIGHTNESS);
  screenOn = true;
}

static void toggleSound() {
  soundSetEnabled(!soundEnabled());
  strlcpy(toast, soundEnabled() ? "Sound on" : "Sound off", sizeof(toast));
  toastUntil = millis() + 1500;
  if (soundEnabled()) soundPing(4);  // let them hear it
}

static void handleTouch() {
  static uint32_t lastPoll = 0, upAt = 0, downAt = 0;
  static bool wakeTouch = false, held = false;
  if (millis() - lastPoll < 20) return;
  lastPoll = millis();
  int x, y;
  bool now = amoledTouch(x, y);
  if (now && !touchDown && millis() - upAt > 200) {
    touchDown = true;
    downAt = millis();
    held = false;
    wakeTouch = !screenOn;  // a touch on a dark screen only wakes it
    wake();
  } else if (now && touchDown) {
    lastActivity = millis();
    if (!held && !wakeTouch && millis() - downAt > 1000) {
      held = true;
      toggleSound();
    }
  } else if (!now && touchDown) {
    touchDown = false;
    upAt = millis();
    if (!wakeTouch && !held) {  // a tap
      view = view == V_RADAR ? V_LIST : V_RADAR;
      listSince = millis();
    }
  }
}

// Ping sounds: when the sweep passes a coloured plane, play its note. Runs
// whether or not the screen is on.
static void pingSounds() {
  static float lastSweep = -1;
  float sweep = sweepDeg();
  if (lastSweep < 0) { lastSweep = sweep; return; }
  float moved = fmodf(sweep - lastSweep + 360.0f, 360.0f);
  if (moved <= 0 || moved > 90) { lastSweep = sweep; return; }  // first frame / long stall
  for (int i = 0; i < list.count; i++) {
    int s = slotOf(list.ac[i].hex);
    if (s < 0) continue;
    float lat, lon;
    int x, y;
    currentPos(list.ac[i], lat, lon);
    if (!toScreen(lat, lon, x, y)) continue;
    float since = sincePass(x, y, sweep);
    if (since < moved) soundPing(s);  // the sweep crossed it since last time
  }
  lastSweep = sweep;
}

static void drawToast() {
  if ((int32_t)(millis() - toastUntil) >= 0) return;
  int w = cv.textWidth(toast, 4) + 40;
  cv.fillRoundRect(W / 2 - w / 2, H / 2 - 26, w, 52, 12, 0x2104);
  cv.drawRoundRect(W / 2 - w / 2, H / 2 - 26, w, 52, 12, C_DIM);
  cv.setTextDatum(MC_DATUM);
  cv.setTextColor(TFT_WHITE);
  cv.drawString(toast, W / 2, H / 2 + 1, 4);
}

// ---------------------------------------------------------------------------
void uiBegin() {
  amoledBegin();  // also starts I2C
  amoledBrightness(KEYCHAIN_BRIGHTNESS);
  powerBegin();
  soundBegin();
  lastActivity = millis();
  cv.setColorDepth(16);
  cvOk = cv.createSprite(W, H) != nullptr;  // PSRAM
  if (!cvOk) Serial.println("[ui] couldn't allocate the frame buffer");
  coreInitZoom();
}

void uiSplash(const char* title, const char* line1, const char* line2) {
  if (!cvOk) return;
  cv.fillSprite(C_BG);
  cv.setTextDatum(MC_DATUM);
  cv.setTextColor(0x07FF);
  cv.drawString(title, W / 2, H / 2 - 40, 4);
  cv.setTextColor(TFT_WHITE);
  if (line1) cv.drawString(line1, W / 2, H / 2 + 10, 2);
  if (line2) cv.drawString(line2, W / 2, H / 2 + 34, 2);
  present();
}

void uiShowPortal(const char*) {}  // the keychain never opens a setup portal
int uiLightReading() { return -1; }  // no light sensor
void uiMapReady(bool ok) { mapReady = ok; }

void uiLoop() {
  handleTouch();
  static uint32_t lastButton = 0;
  if (millis() - lastButton > 100) {  // PWR button: sound on/off (and wake)
    lastButton = millis();
    if (powerButtonPressed()) {
      wake();
      toggleSound();
    }
  }
  CoreUpdate cu = coreUpdate();
  if (cu.fresh) updateSlots();
  pingSounds();
  readBattery();
  if (view == V_LIST && millis() - listSince > KEYCHAIN_LIST_SEC * 1000UL) view = V_RADAR;

  // Screen off after a while without a touch (everything else keeps running)
  if (screenOn && millis() - lastActivity > KEYCHAIN_SCREEN_OFF_SEC * 1000UL) {
    amoledSleep(true);
    screenOn = false;
    view = V_RADAR;
  }
  if (!screenOn) {
    delay(15);  // nothing to draw: idle a little more to save battery
    return;
  }

  static uint32_t lastFrame = 0;
  uint32_t period = view == V_RADAR ? 50 : 250;  // the list only changes as routes arrive
  if (millis() - lastFrame < period) return;
  lastFrame = millis();
  if (view == V_RADAR) drawRadar();
  else drawList();
  drawToast();
  present();
}
#endif  // BOARD_AMOLED18
