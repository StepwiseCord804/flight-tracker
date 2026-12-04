#include "parse.h"
#include <ArduinoJson.h>
#include "net.h"

static const uint32_t READ_TIMEOUT_MS = 8000;

// ---------------------------------------------------------------------------
// The aircraft parser builds hundreds of small JSON documents per fetch. With
// the normal allocator that's hundreds of malloc/free pairs while TLS holds
// ~40 KB, which fragments the heap until a 1 KB pool can't be had ("JSON:
// NoMemory"). Instead it works in one fixed buffer: the filter first, then
// each aircraft on top of it, wiped back to the filter before the next one.
// ---------------------------------------------------------------------------
class ArenaAllocator : public ArduinoJson::Allocator {
 public:
  ArenaAllocator(uint8_t* buf, size_t size) : buf_(buf), size_(size) {}

  void* allocate(size_t n) override {
    n = round8(n);
    if (used_ + HDR + n > size_) return nullptr;
    uint8_t* p = buf_ + used_ + HDR;
    setSize(p, n);
    used_ += HDR + n;
    if (used_ > peak_) peak_ = used_;
    return p;
  }
  void deallocate(void*) override {}  // freed all at once by reset()
  void* reallocate(void* ptr, size_t n) override {
    if (!ptr) return allocate(n);
    uint8_t* p = (uint8_t*)ptr;
    size_t old = sizeOf(p);
    n = round8(n);
    if (p + old == buf_ + used_) {  // the newest block: grow or shrink in place
      if ((size_t)(p - buf_) + n > size_) return nullptr;
      used_ = (p - buf_) + n;
      setSize(p, n);
      if (used_ > peak_) peak_ = used_;
      return p;
    }
    if (n <= old) return p;
    void* q = allocate(n);
    if (q) memcpy(q, p, old);
    return q;
  }

  size_t mark() const { return used_; }
  void reset(size_t to = 0) { used_ = to; }
  size_t peak() const { return peak_; }
  size_t size() const { return size_; }

 private:
  static const size_t HDR = 8;  // keeps blocks 8-byte aligned (doubles)
  static size_t round8(size_t n) { return (n + 7) & ~(size_t)7; }
  static size_t sizeOf(uint8_t* p) { uint32_t n; memcpy(&n, p - HDR, 4); return n; }
  static void setSize(uint8_t* p, size_t n) { uint32_t v = n; memcpy(p - HDR, &v, 4); }
  uint8_t* buf_;
  size_t size_, used_ = 0, peak_ = 0;
};

// ArduinoJson's pools are 1 KB on 32-bit (the ESP32: ~3 KB needed in all) but
// 4 KB on 64-bit PCs, where the host tests run.
alignas(8) static uint8_t arenaBuf[sizeof(void*) > 4 ? 20480 : 6144];
static ArenaAllocator arena(arenaBuf, sizeof(arenaBuf));

// A big answer (hundreds of aircraft) keeps data flowing for seconds; without
// a pause now and then the network task never lets the idle task run and the
// task watchdog restarts the ESP32. Sleep 1 ms every 30 ms of work.
static void breathe() {
  static uint32_t last = 0;
  if (millis() - last >= 30) {
    delay(1);
    last = millis();
  }
}

static int readWait(Stream& s) {
  uint32_t t0 = millis();
  while (millis() - t0 < READ_TIMEOUT_MS) {
    int c = s.read();
    if (c >= 0) return c;
    delay(2);
  }
  return -1;
}

static int peekWait(Stream& s) {
  uint32_t t0 = millis();
  while (millis() - t0 < READ_TIMEOUT_MS) {
    int c = s.peek();
    if (c >= 0) return c;
    delay(2);
  }
  return -1;
}

// Advance the stream to just past `"ac":[` or `"aircraft":[` (whitespace ignored).
static bool seekAircraftArray(Stream& s) {
  static const char* keys[] = {"\"ac\":[", "\"aircraft\":["};
  char win[16] = {0};
  const size_t W = sizeof(win) - 1;
  for (uint32_t n = 0; n < 200000; n++) {
    breathe();
    int c = readWait(s);
    if (c < 0) return false;
    if (isspace(c)) continue;
    memmove(win, win + 1, W - 1);
    win[W - 1] = (char)c;
    for (const char* k : keys) {
      size_t kl = strlen(k);
      if (strncmp(win + W - kl, k, kl) == 0) return true;
    }
  }
  return false;
}

void copyTrim(char* dst, size_t len, const char* src) {
  if (!src) { dst[0] = 0; return; }
  while (*src == ' ') src++;
  strlcpy(dst, src, len);
  for (int i = (int)strlen(dst) - 1; i >= 0 && dst[i] == ' '; i--) dst[i] = 0;
}

static int clampInt(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

static bool isEmergencySquawk(const char* sq) {
  return !strcmp(sq, "7500") || !strcmp(sq, "7600") || !strcmp(sq, "7700");
}

static void addAircraft(JsonObject o, AircraftList& out, float homeLat, float homeLon,
                        float radiusNm, uint32_t nowMs) {
  if (!o["lat"].is<float>() || !o["lon"].is<float>()) return;

  float seenPos = o["seen_pos"] | (o["seen"] | 0.0f);
  if (seenPos > STALE_AFTER_SEC) return;

  Aircraft a;
  memset(&a, 0, sizeof(a));
  a.lat = o["lat"];
  a.lon = o["lon"];

  JsonVariant alt = o["alt_baro"];
  if (alt.is<const char*>()) {
    a.onGround = strcmp(alt.as<const char*>(), "ground") == 0;
  } else if (alt.is<float>()) {
    a.altFt = alt.as<int32_t>();
    a.hasAlt = true;
  } else if (o["alt_geom"].is<float>()) {
    a.altFt = o["alt_geom"].as<int32_t>();
    a.hasAlt = true;
  }
  if (a.onGround && !SHOW_GROUND_TRAFFIC) return;

  a.distNm = geo::distanceNm(homeLat, homeLon, a.lat, a.lon);
  if (a.distNm > radiusNm) return;
  a.bearing = geo::bearingDeg(homeLat, homeLon, a.lat, a.lon);

  const char* hex = o["hex"] | "";
  if (*hex == '~') hex++;  // non-ICAO address (TIS-B etc.)
  copyTrim(a.hex, sizeof(a.hex), hex);
  for (char* p = a.hex; *p; p++) *p = toupper(*p);
  copyTrim(a.callsign, sizeof(a.callsign), o["flight"] | "");
  copyTrim(a.reg, sizeof(a.reg), o["r"] | "");
  copyTrim(a.type, sizeof(a.type), o["t"] | "");
  copyTrim(a.squawk, sizeof(a.squawk), o["squawk"] | "");
  copyTrim(a.category, sizeof(a.category), o["category"] | "");

  a.gs = o["gs"].is<float>() ? o["gs"].as<float>() : NAN;
  a.track = o["track"].is<float>()          ? o["track"].as<float>()
            : o["true_heading"].is<float>() ? o["true_heading"].as<float>()
                                            : NAN;
  a.vrateFpm = o["baro_rate"] | (o["geom_rate"] | 0);
  a.seenPos = seenPos;
  a.fetchedMs = nowMs;

  a.altGeomFt = o["alt_geom"].is<float>() ? o["alt_geom"].as<int32_t>() : INT32_MIN;
  a.selAltFt = o["nav_altitude_mcp"].is<float>()   ? o["nav_altitude_mcp"].as<int32_t>()
               : o["nav_altitude_fms"].is<float>() ? o["nav_altitude_fms"].as<int32_t>()
                                                   : INT32_MIN;
  a.ias = o["ias"].is<float>() ? o["ias"].as<int16_t>() : -1;
  a.tas = o["tas"].is<float>() ? o["tas"].as<int16_t>() : -1;
  a.mach1000 = o["mach"].is<float>() ? (uint16_t)roundf(o["mach"].as<float>() * 1000) : 0;
  a.selHdg = o["nav_heading"].is<float>() ? (int16_t)roundf(o["nav_heading"].as<float>()) % 360 : -1;
  a.windDir = o["wd"].is<float>() ? o["wd"].as<int16_t>() : -1;
  a.windKt = o["ws"] | 0;
  a.oatC = o["oat"].is<float>() ? (int8_t)clampInt(o["oat"].as<int>(), -127, 127) : INT8_MIN;
  a.rssi = o["rssi"].is<float>() ? (int8_t)clampInt((int)roundf(o["rssi"].as<float>()), -127, -1) : 0;
  a.dbFlags = o["dbFlags"] | 0;

  const char* src = o["type"] | "";
  a.source = !strncmp(src, "adsb", 4) ? SRC_ADSB : !strncmp(src, "mlat", 4) ? SRC_MLAT
           : !strncmp(src, "tisb", 4) ? SRC_TISB : !strncmp(src, "adsr", 4) ? SRC_ADSR
           : !strncmp(src, "mode_s", 6) ? SRC_MODES : !strncmp(src, "adsc", 4) ? SRC_ADSC
           : SRC_OTHER;

  a.navModes = 0;
  for (JsonVariant m : o["nav_modes"].as<JsonArray>()) {
    const char* s = m | "";
    if (!strcmp(s, "autopilot")) a.navModes |= NAV_AUTOPILOT;
    else if (!strcmp(s, "vnav")) a.navModes |= NAV_VNAV;
    else if (!strcmp(s, "althold")) a.navModes |= NAV_ALTHOLD;
    else if (!strcmp(s, "approach")) a.navModes |= NAV_APPROACH;
    else if (!strcmp(s, "lnav")) a.navModes |= NAV_LNAV;
    else if (!strcmp(s, "tcas")) a.navModes |= NAV_TCAS;
  }

  const char* em = o["emergency"] | "none";
  a.emergency = strcmp(em, "none") != 0 || isEmergencySquawk(a.squawk);

  // Keep only the nearest MAX_AIRCRAFT.
  if (out.count < MAX_AIRCRAFT) {
    out.ac[out.count++] = a;
    return;
  }
  int far = 0;
  for (int i = 1; i < out.count; i++)
    if (out.ac[i].distNm > out.ac[far].distNm) far = i;
  if (a.distNm < out.ac[far].distNm) out.ac[far] = a;
}

const char* parseAircraftStream(Stream& s, AircraftList& out, float homeLat, float homeLon,
                                float radiusNm, uint16_t& seen) {
  static char err[48];
  out.count = 0;
  seen = 0;

  arena.reset();
  JsonDocument filter(&arena);
  for (const char* k : {"hex", "flight", "r", "t", "alt_baro", "alt_geom", "gs", "track",
                        "true_heading", "baro_rate", "geom_rate", "squawk", "emergency",
                        "category", "lat", "lon", "seen_pos", "seen", "nav_altitude_mcp",
                        "nav_altitude_fms", "nav_heading", "ias", "tas", "mach", "wd", "ws", "oat",
                        "rssi", "type", "dbFlags", "nav_modes"})
    filter[k] = true;

  if (!seekAircraftArray(s)) return "No aircraft in response";

  JsonDocument doc(&arena);
  const size_t afterFilter = arena.mark();
  uint32_t nowMs = millis();
  for (;;) {
    breathe();
    int c = peekWait(s);
    if (c < 0) return "Read timeout";
    if (c == ']') break;
    if (c == ',' || isspace(c)) { s.read(); continue; }
    arena.reset(afterFilter);  // forget the previous aircraft (deserializeJson clears doc)
    DeserializationError e = deserializeJson(doc, s, DeserializationOption::Filter(filter));
    if (e) {
      snprintf(err, sizeof(err), "JSON: %s", e.c_str());
      return err;
    }
    seen++;
    if (doc.is<JsonObject>()) addAircraft(doc.as<JsonObject>(), out, homeLat, homeLon, radiusNm, nowMs);
  }

  // Nearest first.
  for (int i = 1; i < out.count; i++) {
    Aircraft t = out.ac[i];
    int j = i - 1;
    while (j >= 0 && out.ac[j].distNm > t.distNm) { out.ac[j + 1] = out.ac[j]; j--; }
    out.ac[j + 1] = t;
  }
  return nullptr;
}

static void readAirport(JsonObject o, Airport& ap) {
  copyTrim(ap.code, sizeof(ap.code), o["iata_code"] | (o["icao_code"] | "?"));
  copyTrim(ap.city, sizeof(ap.city), o["municipality"] | "");
  copyTrim(ap.name, sizeof(ap.name), o["name"] | "");
  ap.lat = o["latitude"].is<float>() ? o["latitude"].as<float>() : NAN;
  ap.lon = o["longitude"].is<float>() ? o["longitude"].as<float>() : NAN;
}

int parseRouteJson(Stream& s, RouteInfo& r) {
  JsonDocument filter;
  JsonObject fr = filter["response"]["flightroute"].to<JsonObject>();
  fr["callsign_iata"] = true;
  fr["airline"]["name"] = true;
  fr["airline"]["callsign"] = true;
  for (const char* k : {"origin", "destination"})
    for (const char* f : {"iata_code", "icao_code", "municipality", "name", "latitude", "longitude"})
      fr[k][f] = true;
  JsonDocument doc;
  if (deserializeJson(doc, s, DeserializationOption::Filter(filter))) return -1;
  JsonObject f = doc["response"]["flightroute"];
  if (f.isNull()) return 0;
  copyTrim(r.flight, sizeof(r.flight), f["callsign_iata"] | "");
  copyTrim(r.airline, sizeof(r.airline), f["airline"]["name"] | "");
  copyTrim(r.radio, sizeof(r.radio), f["airline"]["callsign"] | "");
  readAirport(f["origin"], r.from);
  readAirport(f["destination"], r.to);
  return 1;
}

int parseAirframeJson(Stream& s, AirframeInfo& a) {
  JsonDocument filter;
  JsonObject f = filter["response"]["aircraft"].to<JsonObject>();
  for (const char* k : {"manufacturer", "type", "icao_type", "registered_owner",
                        "registered_owner_country_name"})
    f[k] = true;
  JsonDocument doc;
  if (deserializeJson(doc, s, DeserializationOption::Filter(filter))) return -1;
  JsonObject o = doc["response"]["aircraft"];
  if (o.isNull()) return 0;
  copyTrim(a.maker, sizeof(a.maker), o["manufacturer"] | "");
  copyTrim(a.model, sizeof(a.model), o["type"] | "");
  copyTrim(a.icaoType, sizeof(a.icaoType), o["icao_type"] | "");
  copyTrim(a.owner, sizeof(a.owner), o["registered_owner"] | "");
  copyTrim(a.country, sizeof(a.country), o["registered_owner_country_name"] | "");
  return 1;
}


int parseGeoJson(Stream& s, float& lat, float& lon, char* city, size_t cityLen, int32_t& utcOffsetSec) {
  JsonDocument filter;
  filter["latitude"] = true;
  filter["longitude"] = true;
  filter["city"] = true;
  filter["utc_offset"] = true;  // ipapi.co: "-0800"
  filter["timezone"] = true;    // ipwho.is: {"offset": -28800, ...}; ipapi.co: a name
  JsonDocument doc;
  if (deserializeJson(doc, s, DeserializationOption::Filter(filter))) return -1;
  if (!doc["latitude"].is<float>() || !doc["longitude"].is<float>()) return 0;
  float la = doc["latitude"], lo = doc["longitude"];
  if (la == 0 && lo == 0) return 0;
  lat = la;
  lon = lo;
  copyTrim(city, cityLen, doc["city"] | "");

  utcOffsetSec = INT32_MIN;
  const char* off = doc["utc_offset"] | "";
  if ((off[0] == '+' || off[0] == '-') && strlen(off) >= 5) {
    int hh = (off[1] - '0') * 10 + (off[2] - '0'), mm = (off[3] - '0') * 10 + (off[4] - '0');
    utcOffsetSec = (off[0] == '-' ? -1 : 1) * (hh * 3600 + mm * 60);
  } else if (doc["timezone"]["offset"].is<int>()) {
    utcOffsetSec = doc["timezone"]["offset"].as<int32_t>();
  }
  return 1;
}

int parseWifiLocJson(Stream& s, float& lat, float& lon, int32_t& accuracyM) {
  JsonDocument filter;
  filter["location"]["lat"] = true;
  filter["location"]["lng"] = true;
  filter["accuracy"] = true;
  JsonDocument doc;
  if (deserializeJson(doc, s, DeserializationOption::Filter(filter))) return -1;
  if (!doc["location"]["lat"].is<float>() || !doc["location"]["lng"].is<float>()) return 0;
  lat = doc["location"]["lat"];
  lon = doc["location"]["lng"];
  accuracyM = doc["accuracy"] | 100000;
  return 1;
}

int parseHexdbRoute(Stream& s, char* route, size_t len) {
  JsonDocument filter;
  filter["route"] = true;
  JsonDocument doc;
  if (deserializeJson(doc, s, DeserializationOption::Filter(filter))) return -1;
  const char* r = doc["route"] | "";
  if (strlen(r) < 9) return 0;  // at least "AAAA-BBBB"
  copyTrim(route, len, r);
  return 1;
}

size_t parseArenaPeak() { return arena.peak(); }
size_t parseArenaSize() { return arena.size(); }
