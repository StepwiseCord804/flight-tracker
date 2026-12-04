#include "settings.h"
#include "config.h"
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiManager.h>

Settings settings;
static Preferences prefs;

void settingsLoad() {
  prefs.begin("flights", true);
  settings.lat = prefs.getFloat("lat", DEFAULT_LAT);
  settings.lon = prefs.getFloat("lon", DEFAULT_LON);
  // Boards set up before automatic location existed have no "locset" key:
  // count their location as user-set only if it isn't the built-in default.
  bool isDefault = fabsf(settings.lat - DEFAULT_LAT) < 1e-4f && fabsf(settings.lon - DEFAULT_LON) < 1e-4f;
  settings.locSet = prefs.getBool("locset", !isDefault);
  settings.locCity[0] = 0;
  settings.radiusNm = prefs.getUShort("radius", DEFAULT_RADIUS_NM);
  settings.refreshSec = prefs.getUShort("refresh", DEFAULT_REFRESH_SEC);
  settings.brightness = prefs.getUChar("bright", DEFAULT_BRIGHTNESS);
  settings.zoomIdx = prefs.getUChar("zoom", 255);
  String src = prefs.getString("source", DEFAULT_SOURCE);
  settings.showMap = prefs.getBool("map", SHOW_MAP_DEFAULT);
  settings.autoZoom = prefs.getBool("azoom", false);
  settings.clockMode = prefs.getUChar("clk", DEFAULT_CLOCK_MODE);
  settings.clockFrom = prefs.getUChar("clkf", DEFAULT_CLOCK_FROM);
  settings.clockTo = prefs.getUChar("clkt", DEFAULT_CLOCK_TO);
  settings.clock12h = prefs.getBool("clk12", false);
  settings.tzMinutes = prefs.getShort("tz", TZ_AUTO);
  settings.tzAutoSec = prefs.getInt("tzauto", 0);
  settings.ldrBright = prefs.getUShort("ldrb", LDR_DEFAULT_BRIGHT);
  settings.ldrDark = prefs.getUShort("ldrd", LDR_DEFAULT_DARK);
  settings.alerts = prefs.getUChar("alerts", DEFAULT_ALERTS);
  settings.overheadNm = prefs.getUChar("ohnm", DEFAULT_OVERHEAD_NM);
  settings.overheadMaxFt = prefs.getUShort("ohft", DEFAULT_OVERHEAD_MAX_FT);
  String rare = prefs.getString("rare", DEFAULT_RARE_TYPES);
  prefs.end();
  strlcpy(settings.source, src.c_str(), sizeof(settings.source));
  strlcpy(settings.rareTypes, rare.c_str(), sizeof(settings.rareTypes));

  if (settings.radiusNm < 1) settings.radiusNm = 1;
  if (settings.radiusNm > 250) settings.radiusNm = 250;
  if (settings.refreshSec < 2) settings.refreshSec = 2;
}

void settingsSave() {
  prefs.begin("flights", false);
  prefs.putFloat("lat", settings.lat);
  prefs.putFloat("lon", settings.lon);
  prefs.putBool("locset", settings.locSet);
  prefs.putUShort("radius", settings.radiusNm);
  prefs.putUShort("refresh", settings.refreshSec);
  prefs.putUChar("bright", settings.brightness);
  prefs.putUChar("zoom", settings.zoomIdx);
  prefs.putString("source", settings.source);
  prefs.putBool("map", settings.showMap);
  prefs.putBool("azoom", settings.autoZoom);
  prefs.putUChar("clk", settings.clockMode);
  prefs.putUChar("clkf", settings.clockFrom);
  prefs.putUChar("clkt", settings.clockTo);
  prefs.putBool("clk12", settings.clock12h);
  prefs.putShort("tz", settings.tzMinutes);
  prefs.putInt("tzauto", settings.tzAutoSec);
  prefs.putUShort("ldrb", settings.ldrBright);
  prefs.putUShort("ldrd", settings.ldrDark);
  prefs.putUChar("alerts", settings.alerts);
  prefs.putUChar("ohnm", settings.overheadNm);
  prefs.putUShort("ohft", settings.overheadMaxFt);
  prefs.putString("rare", settings.rareTypes);
  prefs.end();
}

void settingsBuildUrl(char* buf, size_t len) {
  const char* s = settings.source;
  int r = settings.radiusNm;
  if (strncmp(s, "http", 4) == 0) {
    strlcpy(buf, s, len);  // local receiver: fetch everything, filter on device
  } else if (strcmp(s, "adsbfi") == 0) {
    snprintf(buf, len, "https://opendata.adsb.fi/api/v3/lat/%.4f/lon/%.4f/dist/%d",
             settings.lat, settings.lon, r);
  } else if (strcmp(s, "airplaneslive") == 0) {
    snprintf(buf, len, "https://api.airplanes.live/v2/point/%.4f/%.4f/%d",
             settings.lat, settings.lon, r);
  } else {  // adsblol (default)
    snprintf(buf, len, "https://api.adsb.lol/v2/point/%.4f/%.4f/%d",
             settings.lat, settings.lon, r);
  }
}

static_assert(sizeof(SETUP_AP_PASSWORD) == 1 ||
                  (sizeof(SETUP_AP_PASSWORD) >= 9 && sizeof(SETUP_AP_PASSWORD) <= 64),
              "SETUP_AP_PASSWORD must be empty or 8-63 characters (WPA2 rule)");

const char* settingsApPassword() {
  static char pw[64] = "";
  if (pw[0]) return pw;
  if (strlen(SETUP_AP_PASSWORD) >= 8) {
    strlcpy(pw, SETUP_AP_PASSWORD, sizeof(pw));
  } else {
    // Derive 8 digits from the chip's factory MAC: stable per board, and
    // different on every board.
    uint64_t x = ESP.getEfuseMac();
    x ^= x >> 33; x *= 0xff51afd7ed558ccdULL;
    x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL;
    x ^= x >> 33;
    snprintf(pw, sizeof(pw), "%08lu", (unsigned long)(x % 100000000ULL));
  }
  return pw;
}

static char webPass[33] = "";

const char* settingsWebPassword() {
  if (!webPass[0]) {
    prefs.begin("flights", true);
    String p = prefs.getString("webpass", "");
    prefs.end();
    strlcpy(webPass, p.length() ? p.c_str() : settingsApPassword(), sizeof(webPass));
  }
  return webPass;
}

const char* settingsSetWebPassword(const char* pw) {
  size_t n = strlen(pw);
  if (n < 6 || n > 32) return "Password must be 6 to 32 characters";
  for (const char* c = pw; *c; c++)
    if (*c < 33 || *c > 126) return "Password can't contain spaces or special symbols";
  strlcpy(webPass, pw, sizeof(webPass));
  prefs.begin("flights", false);
  prefs.putString("webpass", webPass);
  prefs.end();
  return nullptr;
}

static bool parseNum(const char* s, double lo, double hi, double& out) {
  if (!s) return false;
  while (isspace((uint8_t)*s)) s++;
  char* end;
  out = strtod(s, &end);
  if (end == s) return false;
  while (isspace((uint8_t)*end)) end++;
  return *end == 0 && out >= lo && out <= hi;
}

const char* settingsApply(const char* lat, const char* lon, const char* radius,
                          const char* refresh, const char* source, const char* brightness) {
  double la = settings.lat, lo = settings.lon, r, rf, br = settings.brightness;
  auto blank = [](const char* s) {
    if (!s) return true;
    while (isspace((uint8_t)*s)) s++;
    return *s == 0;
  };
  bool autoLoc = blank(lat) && blank(lon);
  if (!autoLoc) {
    if (blank(lat) || blank(lon))
      return "Enter both latitude and longitude, or leave both empty for automatic";
    if (!parseNum(lat, -90, 90, la)) return "Latitude must be a number from -90 to 90";
    if (!parseNum(lon, -180, 180, lo)) return "Longitude must be a number from -180 to 180";
    if (la == 0 && lo == 0) return "Please enter your location (or leave both empty)";
  }
  if (!parseNum(radius, 1, 250, r)) return "Radius must be 1 to 250 nautical miles";
  if (!parseNum(refresh, 2, 3600, rf)) return "Refresh must be 2 to 3600 seconds";
  if (brightness && !parseNum(brightness, 5, 255, br)) return "Brightness must be 5 to 255";

  char src[sizeof(settings.source)];
  const char* s = source ? source : "";
  while (isspace((uint8_t)*s)) s++;
  strlcpy(src, s, sizeof(src));
  for (int i = strlen(src) - 1; i >= 0 && isspace((uint8_t)src[i]); i--) src[i] = 0;
  bool known = !strcmp(src, "adsblol") || !strcmp(src, "adsbfi") || !strcmp(src, "airplaneslive") ||
               !strncmp(src, "http://", 7) || !strncmp(src, "https://", 8);
  if (!known) return "Source must be adsblol, adsbfi, airplaneslive or an http:// URL";

  if ((uint16_t)r != settings.radiusNm) settings.zoomIdx = 255;  // re-pick zoom
  settings.locSet = !autoLoc;
  settings.lat = la;
  settings.lon = lo;
  settings.radiusNm = (uint16_t)r;
  settings.refreshSec = (uint16_t)rf;
  settings.brightness = (uint8_t)br;
  strlcpy(settings.source, src, sizeof(settings.source));
  settingsSave();
  return nullptr;
}

int32_t settingsUtcOffsetSec() {
  return settings.tzMinutes != TZ_AUTO ? settings.tzMinutes * 60 : settings.tzAutoSec;
}

const char* settingsApplyDisplay(bool showMap, const char* brightness, bool autoZoom,
                                 const char* clockMode, const char* clockFrom,
                                 const char* clockTo, bool clock12h, const char* tz) {
  double br = settings.brightness, mode, from, to, tzh = 0;
  if (brightness && !parseNum(brightness, 0, 255, br)) return "Brightness must be 0 (auto) to 255";
  if (!parseNum(clockMode, 0, 3, mode)) return "Pick when to show the night clock";
  if (!parseNum(clockFrom, 0, 23, from) || !parseNum(clockTo, 0, 23, to))
    return "Night hours must be 0 to 23";
  bool tzAuto = !tz || !*tz || !strcasecmp(tz, "auto");
  if (!tzAuto && !parseNum(tz, -12, 14, tzh)) return "Time zone must be auto, or hours from UTC like -5 or 5.5";
  settings.showMap = showMap;
  settings.brightness = (uint8_t)br;
  settings.autoZoom = autoZoom;
  settings.clockMode = (uint8_t)mode;
  settings.clockFrom = (uint8_t)from;
  settings.clockTo = (uint8_t)to;
  settings.clock12h = clock12h;
  settings.tzMinutes = tzAuto ? TZ_AUTO : (int16_t)lround(tzh * 60);
  settingsSave();
  return nullptr;
}

const char* settingsApplyAlerts(uint8_t alerts, const char* overheadNm, const char* overheadMaxFt,
                                const char* rareTypes) {
  double nm, ft;
  if (!parseNum(overheadNm, 1, 20, nm)) return "Overhead distance must be 1 to 20 nm";
  if (!parseNum(overheadMaxFt, 1000, 45000, ft)) return "Overhead altitude must be 1000 to 45000 ft";
  // Normalise the type list: upper case, comma separated, no spaces
  char types[sizeof(settings.rareTypes)];
  size_t n = 0;
  for (const char* p = rareTypes ? rareTypes : ""; *p && n + 1 < sizeof(types); p++) {
    char c = toupper((uint8_t)*p);
    if (isalnum((uint8_t)c)) types[n++] = c;
    else if ((c == ',' || c == ' ' || c == ';' || c == '\n') && n && types[n - 1] != ',') types[n++] = ',';
  }
  while (n && types[n - 1] == ',') n--;
  types[n] = 0;

  settings.alerts = alerts;
  settings.overheadNm = (uint8_t)nm;
  settings.overheadMaxFt = (uint16_t)ft;
  strlcpy(settings.rareTypes, types, sizeof(settings.rareTypes));
  settingsSave();
  return nullptr;
}

static bool shouldSave = false;

void settingsConnectWifi(bool forcePortal, void (*onPortal)(const char*)) {
  WiFi.mode(WIFI_STA);

  char lat[16], lon[16], radius[8], refresh[8];
  lat[0] = lon[0] = 0;  // empty = automatic
  if (settings.locSet) {
    snprintf(lat, sizeof(lat), "%.5f", settings.lat);
    snprintf(lon, sizeof(lon), "%.5f", settings.lon);
  }
  snprintf(radius, sizeof(radius), "%u", settings.radiusNm);
  snprintf(refresh, sizeof(refresh), "%u", settings.refreshSec);

  WiFiManager wm;
  WiFiManagerParameter hdr("<hr><h3>Flight tracker</h3>");
  WiFiManagerParameter locHelp(
      "<p style='font-size:13px'>Leave latitude and longitude <b>empty</b> to find your "
      "location automatically (accurate to a few miles), or enter exact values.</p>");
  WiFiManagerParameter pLat("lat", "Latitude (empty = automatic)", lat, 15);
  WiFiManagerParameter pLon("lon", "Longitude (empty = automatic)", lon, 15);
  WiFiManagerParameter pRadius("radius", "Radius in nautical miles (1-250)", radius, 5);
  WiFiManagerParameter pRefresh("refresh", "Refresh interval, seconds", refresh, 5);
  WiFiManagerParameter pSource(
      "source", "Source: adsblol, adsbfi, airplaneslive, or http://.../aircraft.json",
      settings.source, sizeof(settings.source) - 1);
  wm.addParameter(&hdr);
  wm.addParameter(&locHelp);
  wm.addParameter(&pLat);
  wm.addParameter(&pLon);
  wm.addParameter(&pRadius);
  wm.addParameter(&pRefresh);
  wm.addParameter(&pSource);

  shouldSave = false;
  wm.setSaveParamsCallback([]() { shouldSave = true; });
  wm.setSaveConfigCallback([]() { shouldSave = true; });
  wm.setConnectTimeout(20);
  wm.setTitle("Flight Tracker");
  static void (*portalCb)(const char*) = nullptr;
  portalCb = onPortal;
  wm.setAPCallback([](WiFiManager* m) {
    if (portalCb) portalCb(m->getConfigPortalSSID().c_str());
  });

  const char* apPass = settingsApPassword();
  bool ok = forcePortal ? wm.startConfigPortal(SETUP_AP_NAME, apPass)
                        : wm.autoConnect(SETUP_AP_NAME, apPass);

  if (shouldSave) {
    const char* err = settingsApply(pLat.getValue(), pLon.getValue(), pRadius.getValue(),
                                    pRefresh.getValue(), pSource.getValue(), nullptr);
    if (err) Serial.printf("[settings] portal values not saved: %s\n", err);
    else Serial.println("[settings] saved from portal");
  }

  if (!ok || WiFi.status() != WL_CONNECTED) {
    Serial.println("[wifi] not connected, restarting");
    delay(1000);
    ESP.restart();
  }
}

void settingsRequestPortal() {
  prefs.begin("flights", false);
  prefs.putBool("portal", true);
  prefs.end();
}

bool settingsTakePortalRequest() {
  prefs.begin("flights", false);
  bool v = prefs.getBool("portal", false);
  if (v) prefs.remove("portal");
  prefs.end();
  return v;
}
