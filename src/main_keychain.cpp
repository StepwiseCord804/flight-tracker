// Flight tracker - keychain build for the Waveshare ESP32-S3-Touch-AMOLED-1.8.
// Nothing to set up: it finds an open WiFi network by itself, works out where
// it is, and shows a radar. Tap for the routes of the coloured planes.
// No settings page, no setup hotspot, no web server: outgoing connections only.
#ifdef BOARD_AMOLED18
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <WiFi.h>
#include "config.h"
#include "settings.h"
#include "net.h"
#include "map.h"
#include "core.h"
#include "ui.h"
#include "openwifi.h"
#include "amoled.h"
#include <esp_sleep.h>
#include <driver/rtc_io.h>

extern const uint8_t mapdata_start[] asm("_binary_data_mapdata_bin_start");
extern const uint8_t mapdata_end[] asm("_binary_data_mapdata_bin_end");

static bool located = false;

// Kept in RTC memory through deep sleep, so waking up is quick: the map is
// shown at once and the last WiFi network is tried before scanning.
RTC_DATA_ATTR static struct {
  bool valid;
  float lat, lon;
  char ssid[33];
} rtcState;

void keychainDeepSleep() {
  rtcState.valid = located;
  rtcState.lat = settings.lat;
  rtcState.lon = settings.lon;
  openWifiCurrent(rtcState.ssid, sizeof(rtcState.ssid));
  Serial.printf("[keychain] deep sleep (wake by touching the screen), WiFi \"%s\"\n", rtcState.ssid);
  Serial.flush();
  amoledPrepareDeepSleep();
  WiFi.disconnect(true);
  pinMode(AMOLED_TOUCH_INT_PIN, INPUT_PULLUP);
  uint32_t t0 = millis();
  while (digitalRead(AMOLED_TOUCH_INT_PIN) == LOW && millis() - t0 < 2000) {  // still touched?
    int x, y;
    amoledTouch(x, y);
    delay(20);
  }
  rtc_gpio_pullup_en((gpio_num_t)AMOLED_TOUCH_INT_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)AMOLED_TOUCH_INT_PIN);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)AMOLED_TOUCH_INT_PIN, 0);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n[boot] Flight Tracker keychain");

  // Wait longer than the default 5 s before treating the board as frozen
  esp_task_wdt_init(FREEZE_RESTART_SEC, true);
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

  bool woke = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0 && rtcState.valid;
  uiBegin();
  uiSplash("Flight Tracker", woke ? "Waking up..." : "Looking for open WiFi...");

  netSetPaused(true);  // until we know where we are
  if (woke) {
    // Show the map where we were straight away; WiFi positioning corrects it
    settings.lat = rtcState.lat;
    settings.lon = rtcState.lon;
    uiMapReady(mapBegin(mapdata_start, mapdata_end - mapdata_start, settings.lat, settings.lon,
                        settings.radiusNm));
    located = true;
    netSetPaused(false);
  }
  openWifiBegin(woke && rtcState.ssid[0] ? rtcState.ssid : nullptr);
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
