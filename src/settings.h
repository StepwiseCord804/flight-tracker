#pragma once
#include <Arduino.h>

struct Settings {
  float lat;
  float lon;
  bool locSet;         // true: user entered lat/lon; false: detect automatically
  char locCity[32];    // place name from automatic detection (not saved)
  uint16_t radiusNm;
  uint16_t refreshSec;
  uint8_t brightness;  // 0 = automatic
  uint8_t zoomIdx;
  char source[128];

  // Display
  bool showMap;
  bool autoZoom;
  uint8_t clockMode;            // 0 off, 1 at night, 2 when the sky is empty, 3 both
  uint8_t clockFrom, clockTo;   // night hours
  bool clock12h;
  int16_t tzMinutes;            // UTC offset set by hand, or TZ_AUTO
  int32_t tzAutoSec;            // UTC offset found online (kept as a fallback)
  uint16_t ldrBright, ldrDark;  // light sensor calibration

  // Alerts
  uint8_t alerts;               // ALERT_* bits
  uint8_t overheadNm;
  uint16_t overheadMaxFt;
  char rareTypes[160];          // comma separated ICAO type codes
};

#define TZ_AUTO INT16_MIN
// UTC offset in effect: the one set by hand, else the one found online.
int32_t settingsUtcOffsetSec();

enum : uint8_t {
  ALERT_OVERHEAD = 1, ALERT_EMERGENCY = 2, ALERT_MILITARY = 4, ALERT_RARE = 8, ALERT_HELI = 16
};
#define DEFAULT_ALERTS (ALERT_OVERHEAD | ALERT_EMERGENCY | ALERT_MILITARY | ALERT_RARE)

extern Settings settings;

void settingsLoad();
void settingsSave();
// Builds the request URL for the configured source into buf.
void settingsBuildUrl(char* buf, size_t len);
// Connects to WiFi, starting the captive setup portal if there are no saved
// credentials (or if forcePortal is true). Never returns without WiFi.
void settingsConnectWifi(bool forcePortal, void (*onPortal)(const char* apName));

// Validates and applies values typed into a form (setup portal or settings
// page), then saves them. Empty lat AND lon means "detect automatically". Either all are applied or none: returns nullptr on
// success, otherwise a message saying what is wrong. brightness may be null.
const char* settingsApply(const char* lat, const char* lon, const char* radius,
                          const char* refresh, const char* source, const char* brightness);

// Alerts form on the settings page. Applied immediately (no restart).
// Returns nullptr on success, otherwise what is wrong.
const char* settingsApplyAlerts(uint8_t alerts, const char* overheadNm, const char* overheadMaxFt,
                                const char* rareTypes);

// Display form (map, brightness, auto-zoom, night clock, time zone).
const char* settingsApplyDisplay(bool showMap, const char* brightness, bool autoZoom,
                                 const char* clockMode, const char* clockFrom,
                                 const char* clockTo, bool clock12h, const char* tz);

// Login for the settings web page: user "admin", password defaults to the
// setup WiFi password until changed on the page.
#define WEB_USER "admin"
const char* settingsWebPassword();
// Returns nullptr on success, otherwise what is wrong with the password.
const char* settingsSetWebPassword(const char* pw);

// Password of the setup WiFi network (SETUP_AP_PASSWORD, or a per-board one).
const char* settingsApPassword();

// Long-press in the UI sets this flag and reboots into the setup portal.
void settingsRequestPortal();
bool settingsTakePortalRequest();
