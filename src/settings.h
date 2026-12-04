#pragma once
#include <Arduino.h>

struct Settings {
  float lat;
  float lon;
  bool locSet;         // true: user entered lat/lon; false: detect automatically
  char locCity[32];    // place name from automatic detection (not saved)
  uint16_t radiusNm;
  uint16_t refreshSec;
  uint8_t brightness;
  uint8_t zoomIdx;
  char source[128];
};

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
