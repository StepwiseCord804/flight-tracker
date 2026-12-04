// CYD Flight Tracker
// Live aircraft around you on an ESP32-2432S028R "Cheap Yellow Display".
#include <Arduino.h>
#include <WiFi.h>
#include "config.h"
#include "settings.h"
#include "net.h"
#include "ui.h"
#include "web.h"
#include "map.h"

// data/mapdata.bin, embedded in flash by platformio.ini (board_build.embed_files)
extern const uint8_t mapdata_start[] asm("_binary_data_mapdata_bin_start");
extern const uint8_t mapdata_end[] asm("_binary_data_mapdata_bin_end");

static void logMem(const char* stage) {
  Serial.printf("[mem] %-12s free %6u  largest block %6u  lowest %6u\n", stage, ESP.getFreeHeap(),
                ESP.getMaxAllocHeap(), ESP.getMinFreeHeap());
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n[boot] CYD Flight Tracker");

  settingsLoad();
  logMem("boot");
  uiBegin();
  logMem("display");

  // Hold the screen during boot (or long-press later) to open the setup portal.
  bool portal = settingsTakePortalRequest();
  if (!portal) {
    uiSplash("Flight Tracker", "Touch & hold the screen now", "to change WiFi / location");
    uint32_t t0 = millis();
    while (millis() - t0 < 2000 && !portal) {
      if (uiIsTouched()) portal = true;
      delay(20);
    }
  }

  uiSplash("Flight Tracker", "Connecting to WiFi...");
  settingsConnectWifi(portal, uiShowPortal);
  logMem("wifi");

  // Location (unless entered by hand) and time zone, from the internet connection
  uiSplash(settings.locSet ? "Setting the clock" : "Finding your location",
           "from your internet connection...");
  float la, lo;
  int32_t off = INT32_MIN;
  char city[32];
  if (netGeolocate(la, lo, city, sizeof(city), off)) {
    if (!settings.locSet) {
      settings.lat = la;  // remembered in case the lookup fails next time
      settings.lon = lo;
      strlcpy(settings.locCity, city, sizeof(settings.locCity));
    }
    if (off != INT32_MIN) settings.tzAutoSec = off;
    settingsSave();
  } else {
    Serial.println("[geo] lookup failed, using last known location and time zone");
  }
  netSetClock();

  bool mapOk = mapBegin(mapdata_start, mapdata_end - mapdata_start, settings.lat, settings.lon,
                        settings.radiusNm);
  uiMapReady(mapOk);
  MapStats ms = mapStats();
  Serial.printf("[map] %s: %u coastline pieces, %u airports, %u runways\n", mapOk ? "ok" : "missing",
                ms.chunks, ms.airports, ms.runways);

  char url[48], where[48];
  snprintf(url, sizeof(url), "Settings: http://%s", WiFi.localIP().toString().c_str());
  if (settings.locSet) snprintf(where, sizeof(where), "Centred on %.3f, %.3f", settings.lat, settings.lon);
  else if (settings.locCity[0]) snprintf(where, sizeof(where), "Centred near %s", settings.locCity);
  else snprintf(where, sizeof(where), "Location not found - set it in Settings");
  uiSplash("Connected", where, url);
  Serial.printf("[boot] IP %s, home %.4f,%.4f, radius %u nm, source %s\n",
                WiFi.localIP().toString().c_str(), settings.lat, settings.lon,
                settings.radiusNm, settings.source);
  webBegin();
  logMem("web");
  delay(3000);

  netBegin();
  logMem("running");
}

void loop() {
  uiLoop();
  webLoop();
  delay(5);
}
