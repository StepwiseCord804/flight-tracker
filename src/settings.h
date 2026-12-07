#pragma once
#include <Arduino.h>

struct Settings {
  float lat;
  float lon;
  bool locSet;         // true: user entered lat/lon; false: detect automatically
  char locCity[32];    // place name from automatic detection (not saved)
  char locMethod[20];  // how the automatic location was found (not saved)
  int32_t locAccuracyM;  // its accuracy in metres, 0 if unknown (not saved)
  uint16_t radiusNm;
  uint16_t refreshSec;
  uint8_t brightness;  // 0 = automatic
  uint8_t zoomIdx;
  char source[128];

  // Display
  bool showMap;
  bool autoZoom;
  bool backupSource;            // switch to another data source if ours fails
  uint8_t airportAlertNm;       // landed / took-off alerts for airports this close
  uint16_t ldrBright, ldrDark;  // light sensor calibration

  // Alerts
  uint8_t alerts;               // ALERT_* bits
  uint8_t overheadNm;
  uint16_t overheadMaxFt;
  char rareTypes[160];          // comma separated ICAO type codes
};


enum : uint8_t {
  ALERT_OVERHEAD = 1, ALERT_EMERGENCY = 2, ALERT_MILITARY = 4, ALERT_RARE = 8, ALERT_HELI = 16,
  ALERT_AIRPORT = 32,  // landed / took off
  ALERT_UFO = 64       // unidentified or strange flying objects
};
#define DEFAULT_ALERTS (ALERT_OVERHEAD | ALERT_EMERGENCY | ALERT_MILITARY | ALERT_RARE | ALERT_AIRPORT | ALERT_UFO)

extern Settings settings;

void settingsLoad();
void settingsSave();
// Builds the request URL for the configured source into buf.
void settingsBuildUrl(char* buf, size_t len);
// Same for any source name (adsblol, adsbfi, airplaneslive or an http URL).
void settingsBuildUrlFor(const char* source, char* buf, size_t len, int radiusNm = 0);  // 0 = setting
// Connects to WiFi, starting the captive setup portal if there are no saved
// credentials (or if forcePortal is true). Never returns without WiFi.
// onWaiting (optional) is called while retrying a saved network that isn't
// reachable (the portal never opens by itself once a network is saved).
void settingsConnectWifi(bool forcePortal, void (*onPortal)(const char* apName),
                         void (*onWaiting)(const char* ssid, int attempt) = nullptr);

// Validates and applies values typed into a form (setup portal or settings
// page), then saves them. Empty lat AND lon means "detect automatically". Either all are applied or none: returns nullptr on
// success, otherwise a message saying what is wrong. brightness may be null.
const char* settingsApply(const char* lat, const char* lon, const char* radius,
                          const char* refresh, const char* source, const char* brightness);

// Alerts form on the settings page. Applied immediately (no restart).
// Returns nullptr on success, otherwise what is wrong.
const char* settingsApplyAlerts(uint8_t alerts, const char* overheadNm, const char* overheadMaxFt,
                                const char* rareTypes, const char* airportNm);

// Display form (map, brightness, auto-zoom).
const char* settingsApplyDisplay(bool showMap, const char* brightness, bool autoZoom);

// Login for the settings web page: user "admin", password defaults to the
// setup WiFi password until changed on the page.
#define WEB_USER "admin"
const char* settingsWebPassword();
// Returns nullptr on success, otherwise what is wrong with the password.
const char* settingsSetWebPassword(const char* pw);

// Password of the setup WiFi network (SETUP_AP_PASSWORD, or a per-board one).
const char* settingsApPassword();

// Restart diagnostics. settingsRestart() records why before restarting;
// settingsNoteBoot() (once at start-up) works out why this start happened.
[[noreturn]] void settingsRestart(const char* why);
void settingsNoteBoot();
const char* settingsStartReason();  // e.g. "crash", "power dip", "you saved settings"
bool settingsStartUnexpected();     // crash / power dip / froze
uint32_t settingsUnexpectedRestarts();  // since the tracker was set up

// Long-press in the UI sets this flag and reboots into the setup portal.
void settingsRequestPortal();
bool settingsTakePortalRequest();
