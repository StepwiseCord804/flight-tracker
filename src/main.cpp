// CYD Flight Tracker
// Live aircraft around you on an ESP32-2432S028R "Cheap Yellow Display".
#include <Arduino.h>
#include <WiFi.h>
#include "config.h"
#include "settings.h"
#include "net.h"
#include "ui.h"

void setup() {
  Serial.begin(115200);
  Serial.println("\n[boot] CYD Flight Tracker");

  settingsLoad();
  uiBegin();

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

  char line[48];
  snprintf(line, sizeof(line), "%.4f, %.4f  r=%unm", settings.lat, settings.lon, settings.radiusNm);
  uiSplash("Connected", WiFi.localIP().toString().c_str(), line);
  Serial.printf("[boot] IP %s, home %.4f,%.4f, radius %u nm, source %s\n",
                WiFi.localIP().toString().c_str(), settings.lat, settings.lon,
                settings.radiusNm, settings.source);
  delay(1200);

  netBegin();
}

void loop() {
  uiLoop();
  delay(5);
}
