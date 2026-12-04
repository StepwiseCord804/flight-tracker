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
    if (code < 0) snprintf(msg, sizeof(msg), "%s", HTTPClient::errorToString(code).c_str());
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

static void readAirport(JsonObject o, Airport& ap) {
  copyTrim(ap.code, sizeof(ap.code), o["iata_code"] | (o["icao_code"] | "?"));
  copyTrim(ap.city, sizeof(ap.city), o["municipality"] | "");
  copyTrim(ap.name, sizeof(ap.name), o["name"] | "");
  ap.lat = o["latitude"].is<float>() ? o["latitude"].as<float>() : NAN;
  ap.lon = o["longitude"].is<float>() ? o["longitude"].as<float>() : NAN;
}

static void lookupRoute(const char* cs) {
  RouteInfo r;
  memset(&r, 0, sizeof(r));
  strlcpy(r.key, cs, sizeof(r.key));

  char url[96];
  snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", cs);
  Request req;
  int code = req.get(url);
  if (code == 200) {
    JsonDocument filter;
    JsonObject fr = filter["response"]["flightroute"].to<JsonObject>();
    fr["callsign_iata"] = true;
    fr["airline"]["name"] = true;
    fr["airline"]["callsign"] = true;
    for (const char* k : {"origin", "destination"})
      for (const char* f : {"iata_code", "icao_code", "municipality", "name", "latitude", "longitude"})
        fr[k][f] = true;
    JsonDocument doc;
    if (!deserializeJson(doc, req.stream(), DeserializationOption::Filter(filter))) {
      JsonObject f = doc["response"]["flightroute"];
      if (!f.isNull()) {
        r.found = true;
        copyTrim(r.flight, sizeof(r.flight), f["callsign_iata"] | "");
        copyTrim(r.airline, sizeof(r.airline), f["airline"]["name"] | "");
        copyTrim(r.radio, sizeof(r.radio), f["airline"]["callsign"] | "");
        readAirport(f["origin"], r.from);
        readAirport(f["destination"], r.to);
      }
    } else {
      r.error = true;
    }
  } else if (code != 404) {  // 404 = callsign not in the database
    r.error = true;
  }
  Serial.printf("[route] %s -> %d%s\n", cs, code, r.found ? "" : r.error ? " (error)" : " (unknown)");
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
    JsonDocument filter;
    JsonObject f = filter["response"]["aircraft"].to<JsonObject>();
    for (const char* k : {"manufacturer", "type", "icao_type", "registered_owner",
                          "registered_owner_country_name", "url_photo_thumbnail"})
      f[k] = true;
    JsonDocument doc;
    if (!deserializeJson(doc, req.stream(), DeserializationOption::Filter(filter))) {
      JsonObject o = doc["response"]["aircraft"];
      if (!o.isNull()) {
        a.found = true;
        copyTrim(a.maker, sizeof(a.maker), o["manufacturer"] | "");
        copyTrim(a.model, sizeof(a.model), o["type"] | "");
        copyTrim(a.icaoType, sizeof(a.icaoType), o["icao_type"] | "");
        copyTrim(a.owner, sizeof(a.owner), o["registered_owner"] | "");
        copyTrim(a.country, sizeof(a.country), o["registered_owner_country_name"] | "");
        copyTrim(a.photoUrl, sizeof(a.photoUrl), o["url_photo_thumbnail"] | "");
      }
    } else {
      a.error = true;
    }
  } else if (code != 404) {
    a.error = true;
  }
  Serial.printf("[aircraft] %s -> %d%s\n", hex, code, a.found ? "" : a.error ? " (error)" : " (unknown)");
  a.done = true;
  a.at = millis();
  Lock l;
  frameCache[frameNext] = a;
  frameNext = (frameNext + 1) % CACHE_N;
  if (!strcmp(pendingFrame, hex)) pendingFrame[0] = 0;
}

// One photo is kept at a time (only the open detail page needs it).
static const size_t PHOTO_MAX = 32 * 1024;
static struct {
  char hex[7];
  uint8_t* data;
  size_t len;
  PhotoState state;
  uint32_t at;
} photo = {"", nullptr, 0, PHOTO_NONE, 0};
static char pendingPhotoHex[7] = "";
static char pendingPhotoUrl[112] = "";

static void downloadPhoto(const char* hex, const char* url) {
  uint8_t* buf = nullptr;
  size_t len = 0;
  Request req;
  int code = req.get(url);
  if (code == 200) {
    int size = req.size();  // -1 if the server didn't say
    size_t cap = (size > 0 && (size_t)size <= PHOTO_MAX) ? size : PHOTO_MAX;
    if (size <= 0 || (size_t)size <= PHOTO_MAX) buf = (uint8_t*)malloc(cap);
    if (buf) {
      Stream& s = req.stream();
      uint32_t t0 = millis();
      while (len < cap) {
        int c = s.read();
        if (c >= 0) {
          buf[len++] = (uint8_t)c;
          t0 = millis();
          continue;
        }
        if (size > 0 && len >= (size_t)size) break;              // got it all
        if (!req.connected() && s.available() <= 0) break;       // server closed
        if (millis() - t0 > STREAM_TIMEOUT_MS) break;            // stalled
        delay(2);
      }
      // A JPEG ends with FF D9; anything else is a truncated download.
      if (len < 4 || buf[len - 2] != 0xFF || buf[len - 1] != 0xD9) {
        free(buf);
        buf = nullptr;
      }
    }
  }
  Serial.printf("[photo] %s -> %d, %u bytes%s\n", hex, code, (unsigned)len, buf ? "" : " (failed)");
  Lock l;
  free(photo.data);
  strlcpy(photo.hex, hex, sizeof(photo.hex));
  photo.data = buf;
  photo.len = buf ? len : 0;
  photo.state = buf ? PHOTO_READY : PHOTO_FAILED;
  photo.at = millis();
  if (!strcmp(pendingPhotoHex, hex)) pendingPhotoHex[0] = 0;
}

PhotoState netPhoto(const char* hex, const char* url, void (*draw)(const uint8_t*, size_t)) {
  if (!url || !url[0]) return PHOTO_NONE;
  Lock l;
  if (!strcmp(photo.hex, hex)) {
    if (photo.state == PHOTO_READY) {
      if (draw) draw(photo.data, photo.len);
      return PHOTO_READY;
    }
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
    if (phex[0]) downloadPhoto(phex, purl);

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

bool netGeolocate(float& lat, float& lon, char* city, size_t cityLen) {
  static const char* urls[] = {"https://ipapi.co/json/", "https://ipwho.is/"};
  for (const char* url : urls) {
    Request req;
    int code = req.get(url);
    if (code != 200) {
      Serial.printf("[geo] %s -> %d\n", url, code);
      continue;
    }
    JsonDocument filter;
    filter["latitude"] = true;
    filter["longitude"] = true;
    filter["city"] = true;
    JsonDocument doc;
    if (deserializeJson(doc, req.stream(), DeserializationOption::Filter(filter))) continue;
    if (!doc["latitude"].is<float>() || !doc["longitude"].is<float>()) continue;
    float la = doc["latitude"], lo = doc["longitude"];
    if (la == 0 && lo == 0) continue;
    lat = la;
    lon = lo;
    copyTrim(city, cityLen, doc["city"] | "");
    Serial.printf("[geo] %.4f, %.4f (%s) from %s\n", lat, lon, city, url);
    return true;
  }
  return false;
}

void netBegin() {
  mtx = xSemaphoreCreateMutex();
  status.nextFetchMs = millis();
  // TLS needs a generous stack.
  xTaskCreatePinnedToCore(netTask, "net", 16384, nullptr, 1, nullptr, 0);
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
