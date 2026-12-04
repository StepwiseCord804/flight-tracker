#include "net.h"
#include "settings.h"
#include "parse.h"
#include "bodystream.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

static SemaphoreHandle_t mtx;
static AircraftList shared;     // last good result, protected by mtx
static AircraftList work;       // parse buffer, only touched by the net task
static NetStatus status;
static volatile bool fetchNow = false;

static const int CACHE_N = 8;
static RouteInfo routeCache[CACHE_N];
static AirframeInfo frameCache[CACHE_N];
static int routeNext = 0, frameNext = 0;
static char pendingRoute[9] = "";
static char pendingFrame[7] = "";

static const char* USER_AGENT = "CYD-FlightTracker/1.0 (ESP32)";
static const uint32_t STREAM_TIMEOUT_MS = 8000;

struct Lock {
  Lock() { xSemaphoreTake(mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(mtx); }
};

// A Stream that fills a fixed buffer (used to receive a photo).
class BufferStream : public Stream {
 public:
  BufferStream(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* b, size_t n) override {
    size_t k = n < cap_ - len_ ? n : cap_ - len_;
    memcpy(buf_ + len_, b, k);
    len_ += k;
    return k;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
  size_t length() const { return len_; }

 private:
  uint8_t* buf_;
  size_t cap_, len_ = 0;
};

static void setError(const char* msg) {
  Lock l;
  strlcpy(status.error, msg, sizeof(status.error));
}

// ---------------------------------------------------------------------------
// HTTP helper: GETs url (http or https) over HTTP/1.1 and exposes the body as
// a stream (de-chunked if needed) that goes straight into the JSON parser.
// ---------------------------------------------------------------------------
class Request {
 public:
  int get(const char* url) {
    bool https = strncmp(url, "https:", 6) == 0;
    if (https) {
      secure.setInsecure();  // public, read-only data; skip CA bundle
      secure.setTimeout(STREAM_TIMEOUT_MS / 1000);
      if (!http.begin(secure, url)) return -1;
    } else {
      plain.setTimeout(STREAM_TIMEOUT_MS / 1000);
      if (!http.begin(plain, url)) return -1;
    }
    http.useHTTP10(false);  // adsb.lol answers HTTP/1.0 with 426
    http.setReuse(false);
    http.setTimeout(STREAM_TIMEOUT_MS);
    http.setConnectTimeout(8000);
    http.setUserAgent(USER_AGENT);
    http.addHeader("Accept", "application/json");
    const char* hdrs[] = {"Retry-After", "Transfer-Encoding"};
    http.collectHeaders(hdrs, 2);
    int code = http.GET();
    if (code > 0) {
      bool chunked = http.header("Transfer-Encoding").indexOf("chunked") >= 0;
      body = new BodyStream(http.getStream(), chunked, STREAM_TIMEOUT_MS);
    }
    return code;
  }
  Stream& stream() { return *body; }
  int size() { return http.getSize(); }
  // Copies the whole body into s using HTTPClient's own block-wise reader.
  int writeTo(Stream* s) { return http.writeToStream(s); }
  bool connected() { return http.connected(); }
  int retryAfter() { return http.header("Retry-After").toInt(); }
  ~Request() {
    delete body;
    http.end();
  }

 private:
  BodyStream* body = nullptr;
  WiFiClientSecure secure;
  WiFiClient plain;
  HTTPClient http;
};

static uint32_t backoffSec = 0;

static void doFetch() {
  char url[200];
  settingsBuildUrl(url, sizeof(url));
  { Lock l; status.fetching = true; }
  Serial.printf("[net] GET %s (heap %u, max block %u)\n", url, ESP.getFreeHeap(),
                ESP.getMaxAllocHeap());

  uint32_t started = millis();
  Request req;
  int code = req.get(url);
  bool ok = false;
  uint16_t seen = 0;
  int retryAfter = 0;

  if (code == 200) {
    const char* err = parseAircraftStream(req.stream(), work, settings.lat, settings.lon,
                                          settings.radiusNm, seen);
    ok = err == nullptr;
    if (err) setError(err);
  } else {
    char msg[48];
    if (code == HTTPC_ERROR_CONNECTION_REFUSED)  // DNS, TCP or TLS setup failed
      snprintf(msg, sizeof(msg), "No connect, %uK free", ESP.getMaxAllocHeap() / 1024);
    else if (code < 0) snprintf(msg, sizeof(msg), "%s", HTTPClient::errorToString(code).c_str());
    else if (code == 429) snprintf(msg, sizeof(msg), "Rate limited (429)");
    else snprintf(msg, sizeof(msg), "HTTP %d", code);
    setError(msg);
    if (code == 429) retryAfter = req.retryAfter();
  }

  uint32_t refreshMs = settings.refreshSec * 1000UL;
  Lock l;
  status.fetching = false;
  status.lastHttpCode = code;
  if (ok) {
    backoffSec = 0;
    work.version = shared.version + 1;
    memcpy(&shared, &work, sizeof(work));
    status.lastOkMs = millis();
    status.totalSeen = seen;
    status.kept = work.count;
    status.error[0] = 0;
    status.nextFetchMs = started + refreshMs;
    Serial.printf("[net] %u aircraft in response, %u kept, %lums\n", seen, work.count,
                  millis() - started);
  } else {
    backoffSec = backoffSec ? min<uint32_t>(backoffSec * 2, 300) : max<uint32_t>(settings.refreshSec, 10);
    if (retryAfter > 0) backoffSec = max<uint32_t>(backoffSec, retryAfter);
    status.nextFetchMs = millis() + backoffSec * 1000UL;
    Serial.printf("[net] fetch failed: %s, retry in %lus\n", status.error, backoffSec);
  }
}

// ---------------------------------------------------------------------------
// adsbdb.com lookups (route, airframe) and photo download
// ---------------------------------------------------------------------------
static const uint32_t LOOKUP_RETRY_MS = 30000;

static void lookupRoute(const char* cs) {
  RouteInfo r;
  memset(&r, 0, sizeof(r));
  strlcpy(r.key, cs, sizeof(r.key));

  char url[96];
  snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", cs);
  Request req;
  int code = req.get(url);
  if (code == 200) {
    int res = parseRouteJson(req.stream(), r);
    r.found = res > 0;
    r.error = res < 0;
  } else if (code != 404) {  // 404 = callsign not in the database
    r.error = true;
  }
  r.code = code;
  Serial.printf("[route] %s -> %d%s (heap %u, max block %u)\n", cs, code,
                r.found ? "" : r.error ? " error" : " unknown", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  r.done = true;
  r.at = millis();
  Lock l;
  routeCache[routeNext] = r;
  routeNext = (routeNext + 1) % CACHE_N;
  if (!strcmp(pendingRoute, cs)) pendingRoute[0] = 0;
}

static void lookupAirframe(const char* hex) {
  AirframeInfo a;
  memset(&a, 0, sizeof(a));
  strlcpy(a.hex, hex, sizeof(a.hex));

  char url[96];
  snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/aircraft/%s", hex);
  Request req;
  int code = req.get(url);
  if (code == 200) {
    int res = parseAirframeJson(req.stream(), a);
    a.found = res > 0;
    a.error = res < 0;
  } else if (code != 404) {
    a.error = true;
  }
  a.code = code;
  Serial.printf("[aircraft] %s -> %d%s (heap %u, max block %u)\n", hex, code,
                a.found ? "" : a.error ? " error" : " unknown", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  a.done = true;
  a.at = millis();
  Lock l;
  frameCache[frameNext] = a;
  frameNext = (frameNext + 1) % CACHE_N;
  if (!strcmp(pendingFrame, hex)) pendingFrame[0] = 0;
}

// One photo is kept at a time (only the open detail page needs it).
static const size_t PHOTO_MAX = 32 * 1024;
static const uint32_t PHOTO_MIN_HEAP = 40 * 1024;  // largest free block needed to try
static struct {
  char hex[7];
  uint8_t* data;
  size_t len;
  PhotoState state;
  int code;
  uint32_t at;
  char by[32];  // photographer
} photo = {"", nullptr, 0, PHOTO_NONE, 0, 0, ""};
static char pendingPhotoHex[7] = "";
static char pendingPhotoUrl[112] = "";

static void finishPhoto(const char* hex, uint8_t* buf, size_t len, PhotoState state, int code,
                        const char* by) {
  Lock l;
  free(photo.data);
  strlcpy(photo.hex, hex, sizeof(photo.hex));
  photo.data = buf;
  photo.len = buf ? len : 0;
  photo.state = state;
  photo.code = code;
  photo.at = millis();
  strlcpy(photo.by, by, sizeof(photo.by));
  if (!strcmp(pendingPhotoHex, hex)) pendingPhotoHex[0] = 0;
}

// Finds a photo for hex on airport-data.com (falling back to adsbdb's link)
// and downloads the thumbnail.
static void downloadPhoto(const char* hex, const char* fallback) {
  char url[112] = "", by[32] = "";
  int apiCode;
  {
    char api[96];
    snprintf(api, sizeof(api), "https://airport-data.com/api/ac_thumb.json?m=%s&n=1", hex);
    Request req;
    apiCode = req.get(api);
    if (apiCode == 200 && parsePhotoJson(req.stream(), url, sizeof(url), by, sizeof(by)) < 0) url[0] = 0;
  }
  Serial.printf("[photo] %s lookup -> %d %s\n", hex, apiCode, url[0] ? url : "(none)");
  if (!url[0] && fallback && fallback[0]) {
    strlcpy(url, fallback, sizeof(url));
    by[0] = 0;
  }
  if (!url[0]) {  // no photo known anywhere (or the lookup failed)
    bool none = apiCode == 200 || apiCode == 404;
    finishPhoto(hex, nullptr, 0, none ? PHOTO_NONE : PHOTO_FAILED, apiCode, "");
    return;
  }

  uint8_t* buf = nullptr;
  size_t len = 0;
  int err = 0;  // why there's no picture: PHOTO_ERR_*
  Request req;
  int code = req.get(url);
  if (code == 200) {
    int size = req.size();  // -1 if the server didn't say
    size_t cap = (size > 0 && (size_t)size <= PHOTO_MAX) ? size : PHOTO_MAX;
    if (size > (int)PHOTO_MAX) err = PHOTO_ERR_TOO_BIG;
    else if (!(buf = (uint8_t*)malloc(cap))) err = PHOTO_ERR_NO_MEMORY;
    else {
      BufferStream out(buf, cap);
      int r = req.writeTo(&out);
      len = out.length();
      // A JPEG starts with FF D8 and ends with FF D9 (allow a few trailing bytes)
      bool ends = false;
      for (size_t back = 2; back <= 17 && back <= len && !ends; back++)
        ends = buf[len - back] == 0xFF && buf[len - back + 1] == 0xD9;
      // The decoder on the board only handles baseline JPEGs, not progressive ones.
      bool progressive = false;
      for (size_t i = 2; i + 4 < len && buf[i] == 0xFF;) {
        uint8_t m = buf[i + 1];
        if (m == 0xC2) { progressive = true; break; }
        if (m == 0xC0 || m == 0xC1 || m == 0xDA) break;  // baseline frame / scan data
        i += 2 + ((buf[i + 2] << 8) | buf[i + 3]);
      }
      if (progressive && ends) {
        err = PHOTO_ERR_PROGRESSIVE;
        free(buf);
        buf = nullptr;
      } else if (r < 0 || len < 4 || buf[0] != 0xFF || buf[1] != 0xD8 || !ends) {
        Serial.printf("[photo] bad download: result %d, %u of %d bytes\n", r, (unsigned)len, size);
        err = r < 0 ? PHOTO_ERR_CUT_OFF : PHOTO_ERR_NOT_JPEG;
        free(buf);
        buf = nullptr;
      }
    }
  }
  Serial.printf("[photo] %s -> %d, %u bytes%s (heap %u, max block %u)\n", hex, code,
                (unsigned)len, buf ? "" : " failed", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  finishPhoto(hex, buf, len, buf ? PHOTO_READY : PHOTO_FAILED, code == 200 && !buf ? err : code, by);
}

PhotoState netPhoto(const char* hex, const char* url, void (*draw)(const uint8_t*, size_t),
                    int* errCode, char* credit, size_t creditLen) {
  if (!url) url = "";
  Lock l;
  bool mine = !strcmp(photo.hex, hex);
  if (errCode) *errCode = mine ? photo.code : 0;
  if (credit && creditLen) strlcpy(credit, mine ? photo.by : "", creditLen);
  if (mine) {
    if (photo.state == PHOTO_READY) {
      if (draw) draw(photo.data, photo.len);
      return PHOTO_READY;
    }
    if (photo.state == PHOTO_NONE) return PHOTO_NONE;
    if (photo.state == PHOTO_FAILED && millis() - photo.at < LOOKUP_RETRY_MS) return PHOTO_FAILED;
  }
  strlcpy(pendingPhotoHex, hex, sizeof(pendingPhotoHex));
  strlcpy(pendingPhotoUrl, url, sizeof(pendingPhotoUrl));
  return PHOTO_LOADING;
}

bool netGetRoute(const char* cs, RouteInfo& out) {
  if (!ENABLE_ROUTE_LOOKUP || !cs || !cs[0]) return false;
  Lock l;
  for (auto& r : routeCache) {
    if (!r.done || strcmp(r.key, cs) != 0) continue;
    if (r.error && millis() - r.at > LOOKUP_RETRY_MS) { r.done = false; break; }  // retry
    out = r;
    return true;
  }
  strlcpy(pendingRoute, cs, sizeof(pendingRoute));
  return false;
}

bool netGetAirframe(const char* hex, AirframeInfo& out) {
  if (!ENABLE_ROUTE_LOOKUP || !hex || !hex[0]) return false;
  Lock l;
  for (auto& a : frameCache) {
    if (!a.done || strcmp(a.hex, hex) != 0) continue;
    if (a.error && millis() - a.at > LOOKUP_RETRY_MS) { a.done = false; break; }
    out = a;
    return true;
  }
  strlcpy(pendingFrame, hex, sizeof(pendingFrame));
  return false;
}

// ---------------------------------------------------------------------------
static void refreshTimeZone();

static void netTask(void*) {
  uint32_t lastReconnect = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      setError("WiFi disconnected");
      if (millis() - lastReconnect > 15000) {
        lastReconnect = millis();
        WiFi.reconnect();
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    uint32_t next;
    { Lock l; next = status.nextFetchMs; }
    if (fetchNow || (int32_t)(millis() - next) >= 0) {
      fetchNow = false;
      doFetch();
    }

    char cs[9], hex[7], phex[7], purl[112];
    {
      Lock l;
      strlcpy(cs, pendingRoute, sizeof(cs));
      strlcpy(hex, pendingFrame, sizeof(hex));
      strlcpy(phex, pendingPhotoHex, sizeof(phex));
      strlcpy(purl, pendingPhotoUrl, sizeof(purl));
    }
    if (cs[0]) lookupRoute(cs);
    if (hex[0]) lookupAirframe(hex);
    refreshTimeZone();

    if (phex[0]) {
      // A photo is the least important download: if memory is short (another
      // HTTPS connection needs ~40 KB) skip it rather than risk the main fetch.
      if (ESP.getMaxAllocHeap() < PHOTO_MIN_HEAP) {
        Serial.printf("[photo] skipped: largest free block %u bytes\n", ESP.getMaxAllocHeap());
        finishPhoto(phex, nullptr, 0, PHOTO_FAILED, PHOTO_ERR_LOW_MEMORY, "");
      } else {
        downloadPhoto(phex, purl);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

bool netGeolocate(float& lat, float& lon, char* city, size_t cityLen, int32_t& utcOffsetSec) {
  static const char* urls[] = {"https://ipapi.co/json/", "https://ipwho.is/"};
  for (const char* url : urls) {
    Request req;
    int code = req.get(url);
    if (code != 200) {
      Serial.printf("[geo] %s -> %d\n", url, code);
      continue;
    }
    float la, lo;
    char c[32];
    int32_t off;
    if (parseGeoJson(req.stream(), la, lo, c, sizeof(c), off) != 1) {
      Serial.printf("[geo] %s: no location in the answer (rate limited?)\n", url);
      continue;
    }
    lat = la;
    lon = lo;
    strlcpy(city, c, cityLen);
    utcOffsetSec = off;
    Serial.printf("[geo] %.4f, %.4f (%s) UTC%+ld s, from %s\n", lat, lon, city, (long)off, url);
    return true;
  }
  return false;
}

void netSetClock() {
  configTime(settingsUtcOffsetSec(), 0, NTP_SERVER_1, NTP_SERVER_2);
  Serial.printf("[time] UTC offset %ld s\n", (long)settingsUtcOffsetSec());
}

// Re-checks the time zone now and then, so summer time changes apply.
static void refreshTimeZone() {
  static uint32_t last = millis();
  if (millis() - last < 6UL * 3600 * 1000) return;
  last = millis();
  float la, lo;
  char city[32];
  int32_t off = INT32_MIN;
  if (netGeolocate(la, lo, city, sizeof(city), off) && off != INT32_MIN && off != settings.tzAutoSec) {
    settings.tzAutoSec = off;
    settingsSave();
    netSetClock();
  }
}

static TaskHandle_t netTaskHandle = nullptr;
static const uint32_t NET_STACK = 16384;

uint32_t netStackFree() {
  return netTaskHandle ? uxTaskGetStackHighWaterMark(netTaskHandle) : 0;
}

void netBegin() {
  mtx = xSemaphoreCreateMutex();
  status.nextFetchMs = millis();
  // TLS needs a generous stack.
  xTaskCreatePinnedToCore(netTask, "net", NET_STACK, nullptr, 1, &netTaskHandle, 0);
}

bool netGetAircraft(AircraftList& out) {
  Lock l;
  if (shared.version == out.version) return false;
  memcpy(&out, &shared, sizeof(shared));
  return true;
}

NetStatus netGetStatus() {
  Lock l;
  return status;
}

void netFetchNow() { fetchNow = true; }
