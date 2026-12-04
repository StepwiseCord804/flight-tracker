#ifdef BOARD_AMOLED18
#include "openwifi.h"
#include "config.h"
#include "net.h"
#include <WiFi.h>
#include <HTTPClient.h>

// How often to re-check things: normal / pocket mode (screen asleep)
static const uint32_t RELOCATE_MS[2] = {5 * 60 * 1000UL, 10 * 60 * 1000UL};  // position
static const uint32_t CHECK_MS[2] = {60 * 1000UL, 3 * 60 * 1000UL};          // internet
static const uint32_t RESCAN_MS[2] = {10 * 1000UL, 60 * 1000UL};             // no open WiFi found
static volatile bool pocket = false;
static char preferred[33] = "";  // network that worked before a deep sleep: try it first
static const uint32_t SKIP_MS = 15 * 60 * 1000UL;     // leave a dud network alone this long

static SemaphoreHandle_t lock;
static char statusText[40] = "Looking for open WiFi";
static float newLat, newLon;
static bool newLocation = false;

// Networks that didn't work (login page, no internet), by name
static struct { char ssid[33]; uint32_t until; } skip[8];
static int skipNext = 0;

static void setStatus(const char* fmt, const char* arg = "") {
  xSemaphoreTake(lock, portMAX_DELAY);
  snprintf(statusText, sizeof(statusText), fmt, arg);
  xSemaphoreGive(lock);
}

static bool skipped(const String& ssid) {
  for (auto& s : skip)
    if (s.ssid[0] && ssid == s.ssid && (int32_t)(millis() - s.until) < 0) return true;
  return false;
}

static void skipNetwork(const String& ssid) {
  strlcpy(skip[skipNext].ssid, ssid.c_str(), sizeof(skip[0].ssid));
  skip[skipNext].until = millis() + SKIP_MS;
  skipNext = (skipNext + 1) % 8;
}

// Real internet, not a login page: these addresses answer with a fixed reply
// that hotspot login pages can't fake.
static bool internetWorks() {
  {
    WiFiClient c;
    HTTPClient http;
    http.setTimeout(6000);
    http.setConnectTimeout(6000);
    if (http.begin(c, "http://connectivitycheck.gstatic.com/generate_204")) {
      int code = http.GET();
      http.end();
      if (code == 204) return true;
      if (code > 0) return false;  // something answered instead: a login page
    }
  }
  WiFiClient c;
  HTTPClient http;
  http.setTimeout(6000);
  if (!http.begin(c, "http://captive.apple.com/hotspot-detect.html")) return false;
  bool ok = http.GET() == 200 && http.getString().indexOf("Success") >= 0;
  http.end();
  return ok;
}

static void locate() {
  float la, lo;
  int32_t acc = 0, off;
  char city[32];
  if (netWifiLocate(la, lo, acc) && acc <= WIFI_LOC_MAX_M) {
    Serial.printf("[openwifi] position from WiFi +-%ld m\n", (long)acc);
  } else if (netGeolocate(la, lo, city, sizeof(city), off)) {
    Serial.println("[openwifi] position from the internet address (rough)");
  } else {
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  newLat = la;
  newLon = lo;
  newLocation = true;
  xSemaphoreGive(lock);
}

static void wifiTask(void*) {
  bool online = false;
  uint32_t lastCheck = 0, lastLocate = 0;
  for (;;) {
    if (online && WiFi.status() == WL_CONNECTED) {
      if (millis() - lastCheck > CHECK_MS[pocket]) {
        lastCheck = millis();
        if (!internetWorks()) {
          Serial.println("[openwifi] internet gone, looking again");
          skipNetwork(WiFi.SSID());
          WiFi.disconnect();
          online = false;
          continue;
        }
      }
      if (millis() - lastLocate > RELOCATE_MS[pocket]) {
        lastLocate = millis();
        locate();
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    // Straight back to the network that worked before (after a deep sleep)
    if (preferred[0]) {
      setStatus("Trying %s", preferred);
      WiFi.begin(preferred);
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) vTaskDelay(pdMS_TO_TICKS(100));
      bool ok = WiFi.status() == WL_CONNECTED && internetWorks();
      if (ok) {
        online = true;
        lastCheck = lastLocate = millis();
        setStatus("WiFi: %s", preferred);
        Serial.printf("[openwifi] back on \"%s\"\n", preferred);
        preferred[0] = 0;
        locate();
        continue;
      }
      preferred[0] = 0;
      WiFi.disconnect();
    }

    // Not online: find open networks, strongest first
    online = false;
    setStatus("Looking for open WiFi");
    WiFi.disconnect();
    int n = WiFi.scanNetworks();
    int order[24], m = 0;
    for (int i = 0; i < n && m < 24; i++)
      if (WiFi.encryptionType(i) == WIFI_AUTH_OPEN && WiFi.SSID(i).length() && !skipped(WiFi.SSID(i)))
        order[m++] = i;
    for (int a = 0; a < m; a++)  // sort by signal
      for (int b = a + 1; b < m; b++)
        if (WiFi.RSSI(order[b]) > WiFi.RSSI(order[a])) { int t = order[a]; order[a] = order[b]; order[b] = t; }
    String names[24];
    for (int k = 0; k < m; k++) names[k] = WiFi.SSID(order[k]);
    WiFi.scanDelete();
    if (!m) {
      setStatus("No open WiFi nearby");
      for (uint32_t t0 = millis(); millis() - t0 < RESCAN_MS[pocket];) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (!pocket && RESCAN_MS[0] < millis() - t0) break;  // woken up: look again sooner
      }
      continue;
    }

    for (int k = 0; k < m && !online; k++) {
      setStatus("Trying %s", names[k].c_str());
      Serial.printf("[openwifi] trying \"%s\"\n", names[k].c_str());
      WiFi.begin(names[k].c_str());  // open network: no password
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) vTaskDelay(pdMS_TO_TICKS(200));
      if (WiFi.status() == WL_CONNECTED && internetWorks()) {
        online = true;
        lastCheck = lastLocate = millis();
        setStatus("WiFi: %s", names[k].c_str());
        Serial.printf("[openwifi] online via \"%s\"\n", names[k].c_str());
        locate();  // probably somewhere new
      } else {
        Serial.printf("[openwifi] \"%s\" has no internet (or a login page)\n", names[k].c_str());
        skipNetwork(names[k]);
        WiFi.disconnect();
        vTaskDelay(pdMS_TO_TICKS(500));
      }
    }
    if (!online) vTaskDelay(pdMS_TO_TICKS(3000));
  }
}

void openWifiBegin(const char* tryFirst) {
  if (tryFirst) strlcpy(preferred, tryFirst, sizeof(preferred));
  lock = xSemaphoreCreateMutex();
  WiFi.mode(WIFI_STA);  // client only: no access point, nothing to connect to
  WiFi.setAutoReconnect(false);
  WiFi.persistent(false);  // don't store networks in flash
  xTaskCreatePinnedToCore(wifiTask, "openwifi", 12288, nullptr, 1, nullptr, 0);
}

void openWifiStatus(char* buf, size_t len) {
  xSemaphoreTake(lock, portMAX_DELAY);
  strlcpy(buf, statusText, len);
  xSemaphoreGive(lock);
}

bool openWifiTakeLocation(float& lat, float& lon) {
  xSemaphoreTake(lock, portMAX_DELAY);
  bool got = newLocation;
  if (got) {
    lat = newLat;
    lon = newLon;
    newLocation = false;
  }
  xSemaphoreGive(lock);
  return got;
}
#endif  // BOARD_AMOLED18

#ifdef BOARD_AMOLED18
void openWifiSetPocket(bool on) { pocket = on; }

void openWifiCurrent(char* ssid, size_t len) {
  if (WiFi.status() == WL_CONNECTED) strlcpy(ssid, WiFi.SSID().c_str(), len);
  else if (len) ssid[0] = 0;
}
#endif
