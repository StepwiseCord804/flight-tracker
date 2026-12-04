#pragma once
#include <Arduino.h>

struct Settings {
  float lat;
  float lon;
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

// Password of the setup WiFi network (SETUP_AP_PASSWORD, or a per-board one).
const char* settingsApPassword();

// Long-press in the UI sets this flag and reboots into the setup portal.
void settingsRequestPortal();
bool settingsTakePortalRequest();
