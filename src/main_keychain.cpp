// Flight tracker - keychain build for the Waveshare ESP32-S3-Touch-AMOLED-1.8.
// Nothing to set up: it finds an open WiFi network by itself, works out where
// it is, and shows a radar. Tap for the routes of the coloured planes.
// No settings page, no setup hotspot, no web server: outgoing connections only.
#ifdef BOARD_AMOLED18
#include <Arduino.h>
#include <WiFi.h>
#include "config.h"
#include "settings.h"
#include "net.h"
#include "map.h"
#include "core.h"
#include "ui.h"
#include "openwifi.h"

extern const uint8_t mapdata_start[] asm("_binary_data_mapdata_bin_start");
extern const uint8_t mapdata_end[] asm("_binary_data_mapdata_bin_end");

static bool located = false;

void setup() {
  Serial.begin(115200);
  Serial.println("\n[boot] Flight Tracker keychain");

  settingsLoad();
  // Fixed behaviour: nothing is configurable on the keychain
  settings.locSet = false;
  settings.radiusNm = KEYCHAIN_RADIUS_NM;
  settings.refreshSec = DEFAULT_REFRESH_SEC;
  strlcpy(settings.source, "adsblol", sizeof(settings.source));
  settings.backupSource = true;
  settings.autoZoom = true;
  settings.showMap = true;
  settings.alerts = 0;
  settings.zoomIdx = 255;

  uiBegin();
  uiSplash("Flight Tracker", "Looking for open WiFi...");

  netSetPaused(true);  // until we know where we are
  openWifiBegin();
  netBegin();
}

void loop() {
  float lat, lon;
  if (openWifiTakeLocation(lat, lon)) {
    bool moved = !located || geo::distanceNm(settings.lat, settings.lon, lat, lon) > 0.5f;
    settings.lat = lat;
    settings.lon = lon;
    if (moved) {
      uiMapReady(mapBegin(mapdata_start, mapdata_end - mapdata_start, lat, lon, settings.radiusNm));
      clearTrails();  // they're stored relative to the old position
      Serial.printf("[keychain] centred on %.4f, %.4f\n", lat, lon);
    }
    located = true;
    netSetPaused(false);
    if (moved) netFetchNow();
  }
  uiLoop();
  delay(5);
}
#endif  // BOARD_AMOLED18
