#include "core.h"
#include "settings.h"
#include "map.h"

AircraftList list;
char selHex[7] = "";
Aircraft selCopy;
bool selValid = false;
uint8_t zoomIdx = 0, zoomCount = 0;
float centerDx = 0, centerDy = 0;
char followHex[7] = "";
bool mapReady = false;

uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

uint16_t hsv565(float h, float s, float v) {
  float c = v * s, x = c * (1 - fabsf(fmodf(h / 60.0f, 2) - 1)), m = v - c;
  float r, g, b;
  if (h < 60) { r = c; g = x; b = 0; }
  else if (h < 120) { r = x; g = c; b = 0; }
  else if (h < 180) { r = 0; g = c; b = x; }
  else if (h < 240) { r = 0; g = x; b = c; }
  else if (h < 300) { r = x; g = 0; b = c; }
  else { r = c; g = 0; b = x; }
  return rgb565((r + m) * 255, (g + m) * 255, (b + m) * 255);
}

// Altitude colour scale similar to tar1090: orange (low) -> green -> blue -> magenta (high)
uint16_t altColor(const Aircraft& a) {
  if (a.onGround) return COL_DIM;
  if (!a.hasAlt) return COL_LIGHTGREY;
  float alt = a.altFt, h;
  if (alt <= 2000) h = 20;
  else if (alt <= 10000) h = 20 + (alt - 2000) / 8000.0f * 120;
  else if (alt <= 40000) h = 140 + (alt - 10000) / 30000.0f * 160;
  else h = 300;
  return hsv565(h, 0.85f, 1.0f);
}

void fmtAlt(const Aircraft& a, char* buf, size_t len, bool commas) {
  if (a.onGround) snprintf(buf, len, "GND");
  else if (!a.hasAlt) snprintf(buf, len, "---");
  else if (commas && a.altFt >= 1000)
    snprintf(buf, len, "%ld,%03ld", (long)(a.altFt / 1000), (long)(abs(a.altFt) % 1000));
  else snprintf(buf, len, "%ld", (long)a.altFt);
}

void fmtDist(float nm, char* buf, size_t len) {
  if (nm < 10) snprintf(buf, len, "%.1f", nm);
  else snprintf(buf, len, "%d", (int)roundf(nm));
}

// Position now, extrapolated from the last report.
void currentPos(const Aircraft& a, float& lat, float& lon) {
  lat = a.lat;
  lon = a.lon;
  if (!DEAD_RECKONING || isnan(a.gs) || isnan(a.track) || a.onGround) return;
  float t = a.seenPos + (millis() - a.fetchedMs) / 1000.0f;
  if (t > MAX_EXTRAPOLATE_SEC) t = MAX_EXTRAPOLATE_SEC;
  geo::project(a.lat, a.lon, a.track, a.gs * t / 3600.0f, lat, lon);
}

float rangeNm() { return ZOOM_LEVELS_NM[zoomIdx]; }

// Auto-zoom: smallest range that fits the AUTOZOOM_PLANES nearest airborne
// planes. Zooms out at once, but only zooms in once two fetches agree, so it
// doesn't pump in and out.
void autoZoomUpdate(bool now) {
  static int pending = -1;
  if (!settings.autoZoom || !zoomCount || followHex[0]) return;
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


// Returns false if outside the radar circle.
// East/north offset of a position from home, in nautical miles.
void offsetNm(float lat, float lon, float& dx, float& dy) {
  dy = (lat - settings.lat) * 60.0f;
  dx = (lon - settings.lon) * 60.0f * cosf(settings.lat * geo::DEG2RAD);
}

int findSelected() {
  for (int i = 0; i < list.count; i++)
    if (strcmp(list.ac[i].hex, selHex) == 0) return i;
  return -1;
}


void statusText(char* buf, size_t len, uint16_t& col) {
  NetStatus st = netGetStatus();
  if (st.error[0]) {
    snprintf(buf, len, "%s", st.error);
    col = COL_RED;
  } else if (st.lastOkMs == 0) {
    snprintf(buf, len, "Loading...");
    col = COL_YELLOW;
  } else {
    snprintf(buf, len, "%lus ago", (millis() - st.lastOkMs) / 1000);
    col = COL_DIM;
  }
}


ActiveAlert alert = {"", AK_NONE, 0, false, "", ""};
static struct { char hex[7]; uint8_t kind; uint32_t at; } alertLog[24];
static int alertLogNext = 0;

uint16_t alertColor(AlertKind k) {
  switch (k) {
    case AK_DEPARTED:
    case AK_LANDED: return rgb565(0, 110, 130);
    case AK_OVERHEAD: return rgb565(0, 130, 60);
    case AK_HELI: return rgb565(170, 130, 0);
    case AK_RARE: return rgb565(150, 0, 160);
    case AK_UFO: return rgb565(60, 150, 0);
    case AK_MILITARY: return rgb565(30, 80, 200);
    case AK_EMERGENCY: return rgb565(200, 0, 0);
    default: return COL_PANEL;
  }
}

const char* alertName(AlertKind k) {
  switch (k) {
    case AK_DEPARTED: return "TOOK OFF";
    case AK_LANDED: return "LANDED";
    case AK_OVERHEAD: return "OVERHEAD";
    case AK_HELI: return "HELICOPTER";
    case AK_RARE: return "RARE TYPE";
    case AK_UFO: return "UFO";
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

static bool isHeli(const Aircraft& a) { return !strcmp(a.category, "A7") || inTypeList(HELI_TYPES, a.type); }

bool ufoReason(const Aircraft& a, char* buf, size_t len) {
  if (a.onGround) return false;
  // ADS-B emitter categories that aren't ordinary aircraft
  if (!strcmp(a.category, "B6")) return snprintf(buf, len, "drone"), true;
  if (!strcmp(a.category, "B7")) return snprintf(buf, len, "spacecraft"), true;
  if (!strcmp(a.category, "B2")) return snprintf(buf, len, "balloon"), true;
  // Doing what aircraft don't (or a receiver glitch, the usual explanation)
  if (!isnan(a.gs) && a.gs > UFO_MAX_KT) return snprintf(buf, len, "%d kt", (int)a.gs), true;
  if (abs(a.vrateFpm) > UFO_MAX_FPM)
    return snprintf(buf, len, "%s %d ft/min", a.vrateFpm > 0 ? "climbing" : "dropping", abs(a.vrateFpm)), true;
  if (a.hasAlt && a.altFt > UFO_MAX_FT) return snprintf(buf, len, "%ld ft up", (long)a.altFt), true;
  if (a.hasAlt && a.altFt > UFO_HOVER_FT && !isnan(a.gs) && a.gs < UFO_HOVER_KT && !isHeli(a))
    return snprintf(buf, len, "hovering"), true;
  // Unidentified: nothing says what or who it is
  if (!a.callsign[0] && !a.reg[0] && !a.type[0] && a.hasAlt && a.altFt >= UFO_NO_ID_FT)
    return snprintf(buf, len, "no identity"), true;
  return false;
}

// Notable kind regardless of whether that alert is switched on (for radar marks)
AlertKind notableKind(const Aircraft& a) {
  if (a.emergency) return AK_EMERGENCY;
  if (a.dbFlags & DBF_MILITARY) return AK_MILITARY;
  char why[24];
  if (ufoReason(a, why, sizeof(why))) return AK_UFO;
  if (inTypeList(settings.rareTypes, a.type)) return AK_RARE;
  if (isHeli(a)) return AK_HELI;
  return AK_NONE;
}

bool alertEnabled(AlertKind k) {
  switch (k) {
    case AK_DEPARTED:
    case AK_LANDED: return settings.alerts & ALERT_AIRPORT;
    case AK_OVERHEAD: return settings.alerts & ALERT_OVERHEAD;
    case AK_HELI: return settings.alerts & ALERT_HELI;
    case AK_RARE: return settings.alerts & ALERT_RARE;
    case AK_UFO: return settings.alerts & ALERT_UFO;
    case AK_MILITARY: return settings.alerts & ALERT_MILITARY;
    case AK_EMERGENCY: return settings.alerts & ALERT_EMERGENCY;
    default: return false;
  }
}

// Closest approach to home if the plane keeps its course and speed.
// Returns false if it isn't moving in a predictable way.
bool closestApproach(const Aircraft& a, float& secs, float& nm) {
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

int findHex(const char* hex) {
  for (int i = 0; i < list.count; i++)
    if (!strcmp(list.ac[i].hex, hex)) return i;
  return -1;
}

// Returns true if an alert started or ended.
static bool checkAlerts() {
  static uint32_t last = 0;
  if (millis() - last < 1000) return false;
  last = millis();
  bool changed = false;

  int cur = alert.kind != AK_NONE ? findHex(alert.hex) : -1;
  if (alert.kind != AK_NONE && ((int32_t)(millis() - alert.until) >= 0 || (cur < 0 && !alert.fixed))) {
    alert.kind = AK_NONE;  // expired, or the plane left the list
    changed = true;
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
  if (best < 0 || bestKind <= alert.kind) return changed;

  strlcpy(alert.hex, list.ac[best].hex, sizeof(alert.hex));
  alert.kind = bestKind;
  alert.fixed = false;
  uint32_t show = bestKind == AK_OVERHEAD ? (uint32_t)(bestSecs + 25) : ALERT_SHOW_SEC;
  alert.until = millis() + constrain(show, 10u, 180u) * 1000UL;
  auto& e = alertLog[alertLogNext];
  strlcpy(e.hex, alert.hex, sizeof(e.hex));
  e.kind = bestKind;
  e.at = millis();
  alertLogNext = (alertLogNext + 1) % (int)(sizeof(alertLog) / sizeof(alertLog[0]));
  char why[24] = "";
  if (bestKind == AK_UFO) ufoReason(list.ac[best], why, sizeof(why));
  Serial.printf("[alert] %s %s %s\n", alertName(bestKind), list.ac[best].label(), why);
  return true;
}

// Two lines describing the active alert. Returns false if there is none.
bool alertText(char* l1, size_t n1, char* l2, size_t n2) {
  if (alert.kind == AK_NONE) return false;
  if (alert.fixed) {
    strlcpy(l1, alert.l1, n1);
    strlcpy(l2, alert.l2, n2);
    return true;
  }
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
    snprintf(l2, n2, "%s  %s ft  passes %.1f nm away", a.type[0] ? a.type : "", alt,
             closestApproach(a, secs, nm) ? nm : a.distNm);
  } else if (alert.kind == AK_UFO) {
    char why[24] = "", d[8];
    ufoReason(a, why, sizeof(why));
    snprintf(l1, n1, "UFO?  %s", a.label());
    fmtDist(a.distNm, d, sizeof(d));
    snprintf(l2, n2, "%s  %s ft  %s nm %s", why, alt, d, geo::compass(a.bearing));
  } else {
    snprintf(l1, n1, "%s  %s", alertName(alert.kind), a.label());
    char d[8];
    fmtDist(a.distNm, d, sizeof(d));
    snprintf(l2, n2, "%s  %s ft  %s nm %s", a.type[0] ? a.type : "", alt, d, geo::compass(a.bearing));
  }
  return true;
}


// Short position history per aircraft. Slots are stable (matched by hex on
// each fetch); trailOf[i] gives the slot for list.ac[i]. Points are stored as
// east/north offsets from home in 1/100 nm to keep memory small.
Trail trails[MAX_AIRCRAFT];
int8_t trailOf[MAX_AIRCRAFT];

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

uint16_t scale565(uint16_t c, float f) {
  if (f >= 1) return c;
  if (f <= 0) return 0;
  uint16_t r = ((c >> 11) & 31) * f, g = ((c >> 5) & 63) * f, b = (c & 31) * f;
  return (r << 11) | (g << 5) | b;
}


void startFollow(const char* hex) { strlcpy(followHex, hex, sizeof(followHex)); }

void stopFollow() {
  followHex[0] = 0;
  centerDx = centerDy = 0;
}

bool updateFollowCenter() {
  if (!followHex[0]) return false;
  int i = findHex(followHex);
  if (i < 0) {  // left range
    stopFollow();
    return true;
  }
  float lat, lon;
  currentPos(list.ac[i], lat, lon);
  offsetNm(lat, lon, centerDx, centerDy);
  return false;
}


const char* categoryName(const char* c) {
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

const char* sourceName(uint8_t s) {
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

void fmtDuration(float hours, char* buf, size_t len) {
  int m = (int)roundf(hours * 60);
  if (m < 60) snprintf(buf, len, "%d min", m);
  else snprintf(buf, len, "%dh %02dm", m / 60, m % 60);
}


void gatherDetail(DetailInfo& d) {
  int idx = findSelected();
  d.live = idx >= 0;
  if (d.live) selCopy = list.ac[idx];
  float lat, lon;
  currentPos(selCopy, lat, lon);
  d.haveRoute = selCopy.callsign[0] && netGetRoute(selCopy.callsign, d.route, lat, lon, selCopy.track);
  d.haveFrame = netGetAirframe(selCopy.hex, d.frame);
}


// ---------------------------------------------------------------------------
// Landed / took off. The free feeds don't reliably report touchdown and we
// drop ground traffic, so it's inferred: a low plane that wasn't climbing
// vanishes near an airport = landed; a plane that first shows up low and
// climbing near one = took off.
// ---------------------------------------------------------------------------
static const float APT_EVENT_NM = 5;     // how close to the airport
static const int32_t APT_LOW_FT = 2500;  // "low"

struct LowPlane { char hex[7]; char label[9]; char type[5]; char apt[5]; int32_t alt; int16_t vr; };
static LowPlane lowPrev[16];
static int nLowPrev = 0;
static bool haveHistory = false;  // false until the second fetch (nothing to compare with)

// Nearest airport within APT_EVENT_NM of the plane that is itself within the
// alert distance of home. Returns false if none.
static bool nearAirport(const Aircraft& a, char code[5]) {
  if (!mapReady) return false;
  float px, py;
  offsetNm(a.lat, a.lon, px, py);
  float best = APT_EVENT_NM * APT_EVENT_NM;
  bool found = false;
  for (int i = 0; i < mapAirports(); i++) {
    float x, y;
    char c[5];
    uint8_t kind;
    mapAirport(i, x, y, c, kind);
    if (x * x + y * y > (float)settings.airportAlertNm * settings.airportAlertNm) continue;
    float d2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (d2 <= best) { best = d2; strlcpy(code, c, 5); found = true; }
  }
  return found;
}

static bool wasInPreviousList(const char* hex) {
  for (auto& t : trails)
    if (t.n && !strcmp(t.hex, hex)) return true;  // trails still hold the previous fetch
  return false;
}

static bool alertRaised = false;

static void raiseFixedAlert(AlertKind k, const char* hex, const char* l1, const char* l2) {
  if (!alertEnabled(k) || k <= alert.kind || recentlyAlerted(hex, k)) return;
  strlcpy(alert.hex, hex, sizeof(alert.hex));
  alert.kind = k;
  alert.fixed = true;
  strlcpy(alert.l1, l1, sizeof(alert.l1));
  strlcpy(alert.l2, l2, sizeof(alert.l2));
  alert.until = millis() + ALERT_SHOW_SEC * 1000UL;
  auto& e = alertLog[alertLogNext];
  strlcpy(e.hex, hex, sizeof(e.hex));
  e.kind = k;
  e.at = millis();
  alertLogNext = (alertLogNext + 1) % (int)(sizeof(alertLog) / sizeof(alertLog[0]));
  Serial.printf("[alert] %s\n", l1);
  alertRaised = true;
}

// Call on each fresh list, BEFORE updateTrails().
static void detectAirportEvents() {
  char l1[48], l2[64], code[5], alt[16];
  if (haveHistory) {
    // Landed: low, not climbing, near an airport last time; gone (or on the ground) now
    for (int k = 0; k < nLowPrev; k++) {
      const LowPlane& p = lowPrev[k];
      int i = findHex(p.hex);
      if (p.vr > 100 || (i >= 0 && !list.ac[i].onGround)) continue;
      snprintf(l1, sizeof(l1), "%s landed at %s", p.label, p.apt);
      snprintf(l2, sizeof(l2), "%s  last seen at %ld ft", p.type, (long)p.alt);
      raiseFixedAlert(AK_LANDED, p.hex, l1, l2);
    }
    // Took off: new to the list, low and climbing near an airport
    for (int i = 0; i < list.count; i++) {
      const Aircraft& a = list.ac[i];
      if (a.onGround || !a.hasAlt || a.altFt > APT_LOW_FT || a.vrateFpm < 200) continue;
      if (wasInPreviousList(a.hex) || !nearAirport(a, code)) continue;
      fmtAlt(a, alt, sizeof(alt), true);
      snprintf(l1, sizeof(l1), "%s took off from %s", a.label(), code);
      snprintf(l2, sizeof(l2), "%s  climbing through %s ft", a.type, alt);
      raiseFixedAlert(AK_DEPARTED, a.hex, l1, l2);
    }
  }
  // Remember the low planes near airports for next time
  nLowPrev = 0;
  for (int i = 0; i < list.count && nLowPrev < (int)(sizeof(lowPrev) / sizeof(lowPrev[0])); i++) {
    const Aircraft& a = list.ac[i];
    if (a.onGround || !a.hasAlt || a.altFt > APT_LOW_FT || !nearAirport(a, code)) continue;
    LowPlane& p = lowPrev[nLowPrev++];
    strlcpy(p.hex, a.hex, sizeof(p.hex));
    strlcpy(p.label, a.label(), sizeof(p.label));
    strlcpy(p.type, a.type, sizeof(p.type));
    strlcpy(p.apt, code, sizeof(p.apt));
    p.alt = a.altFt;
    p.vr = a.vrateFpm;
  }
  haveHistory = true;
}


void coreInitZoom() {
  zoomCount = 0;
  for (uint16_t z : ZOOM_LEVELS_NM) {
    if (z <= settings.radiusNm || zoomCount == 0) zoomCount++;
    else break;
  }
  if (settings.zoomIdx < zoomCount) zoomIdx = settings.zoomIdx;
  else zoomIdx = zoomCount - 1;  // default: widest that fits
}

CoreUpdate coreUpdate() {
  CoreUpdate u = {false, false, false};
  alertRaised = false;
  u.fresh = netGetAircraft(list);
  if (u.fresh) {
    detectAirportEvents();  // compares with the previous fetch, so before updateTrails()
    updateTrails();
    autoZoomUpdate();
  }
  u.alertChanged = checkAlerts() || alertRaised;
  u.followStopped = updateFollowCenter();
  return u;
}

void clearTrails() {
  for (auto& t : trails) t.n = 0;
  for (auto& o : trailOf) o = -1;
}
