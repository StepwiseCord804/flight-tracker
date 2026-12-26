#include "net.h"
#include "settings.h"
#include "parse.h"
#include "bodystream.h"
#include "route.h"
#include "map.h"
#include "diag.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

static SemaphoreHandle_t mtx;
static AircraftList shared;     // last good result, protected by mtx
static AircraftList work;       // parse buffer, only touched by the net task
static NetStatus status;
static volatile bool fetchNow = false;

#ifdef BOARD_AMOLED18
static const int CACHE_N = 16;  // the keychain lists routes for 8 planes at once
#else
static const int CACHE_N = 8;
#endif
static RouteInfo routeCache[CACHE_N];
static AirframeInfo frameCache[CACHE_N];
static int routeNext = 0, frameNext = 0;
// Route lookups waiting their turn (oldest first), with where each plane is.
struct RouteReq { char cs[9]; float lat, lon, trk; };
static RouteReq routeQueue[8];
static int routeQueueN = 0;
static volatile bool fetchPaused = false;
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

// A connection to one server. The network task keeps its connection open
// between requests to the same server: setting up a secure connection is slow
// on this chip. There is only ever one, because each secure connection needs
// ~45 KB of RAM.
struct Link {
  WiFiClientSecure secure;
  WiFiClient plain;
  HTTPClient http;
  char host[80] = "";   // "https://host" while open
  uint32_t usedAt = 0;

  WiFiClient& client(bool https) { return https ? secure : plain; }
  void close() {
    http.setReuse(false);
    http.end();
    secure.stop();
    plain.stop();
    host[0] = 0;
  }
};

static TaskHandle_t netTaskHandle = nullptr;
static Link* keptLink = nullptr;                    // only touched by the net task
static const uint32_t LINK_IDLE_MS = 45000;         // close it when unused this long
static const uint32_t LINK_MIN_HEAP = 35000;        // or when memory runs short

static void dropLink() {
  if (keptLink && keptLink->host[0]) keptLink->close();
}

static void dropIdleLink() {
  if (keptLink && keptLink->host[0] &&
      (millis() - keptLink->usedAt > LINK_IDLE_MS || ESP.getFreeHeap() < LINK_MIN_HEAP))
    keptLink->close();
}

class Request {
 public:
  Request() {
    keep = netTaskHandle && xTaskGetCurrentTaskHandle() == netTaskHandle;
    if (keep && !keptLink) keptLink = new Link;
    link = keep ? keptLink : new Link;  // other tasks (start-up) use their own
  }
  int get(const char* url) { return send(url, nullptr); }
  // POST a JSON body.
  int post(const char* url, const String& json) { return send(url, &json); }

  Stream& stream() { return *body; }
  int retryAfter() { return link->http.header("Retry-After").toInt(); }
  bool reused = false;  // went over the connection that was already open

  ~Request() {
    // Only a connection whose answer was read to its very end can be reused.
    bool clean = keep && body && body->finish();
    delete body;
    if (clean) {
      link->http.end();  // stays open unless the server asked to close
      if (link->client(https).connected()) {
        strlcpy(link->host, host, sizeof(link->host));
        link->usedAt = millis();
      } else {
        link->close();
      }
    } else {
      link->close();
    }
    if (!keep) delete link;
  }

 private:
  int send(const char* url, const String* postBody) {
    https = strncmp(url, "https:", 6) == 0;
    const char* path = strchr(url + (https ? 8 : 7), '/');
    size_t n = path ? path - url : strlen(url);
    if (n >= sizeof(host)) keep = false, n = sizeof(host) - 1;
    memcpy(host, url, n);
    host[n] = 0;

    WiFiClient& c = link->client(https);
    reused = link->host[0] && !strcmp(link->host, host) && c.connected() && c.available() <= 0;
    if (!reused) link->close();
    int code = attempt(url, postBody);
    if (code < 0 && reused) {  // the server had hung up in the meantime
      Serial.printf("[net] kept connection was gone (%d), opening a new one\n", code);
      link->close();
      reused = false;
      code = attempt(url, postBody);
    }
    if (code > 0) {
      bool chunked = link->http.header("Transfer-Encoding").indexOf("chunked") >= 0;
      body = new BodyStream(c, chunked, STREAM_TIMEOUT_MS, &c, link->http.getSize());  // block reads
    }
    return code;
  }

  int attempt(const char* url, const String* postBody) {
    HTTPClient& http = link->http;
    if (https) {
      link->secure.setInsecure();  // public, read-only data; skip CA bundle
      link->secure.setTimeout(STREAM_TIMEOUT_MS / 1000);
      if (!http.begin(link->secure, url)) return -1;
    } else {
      link->plain.setTimeout(STREAM_TIMEOUT_MS / 1000);
      if (!http.begin(link->plain, url)) return -1;
    }
    http.useHTTP10(false);  // adsb.lol answers HTTP/1.0 with 426
    http.setReuse(keep);
    http.setTimeout(STREAM_TIMEOUT_MS);
    http.setConnectTimeout(8000);
    http.setUserAgent(USER_AGENT);
    http.addHeader("Accept", "application/json");
    const char* hdrs[] = {"Retry-After", "Transfer-Encoding"};
    http.collectHeaders(hdrs, 2);
    if (!postBody) return http.GET();
    http.addHeader("Content-Type", "application/json");
    return http.POST(*postBody);
  }

  Link* link;
  bool keep;
  bool https = false;
  char host[80] = "";
  BodyStream* body = nullptr;
};

static uint32_t backoffSec = 0;

// Only the MAX_AIRCRAFT nearest planes are kept, so asking for everything in
// a big radius mostly downloads planes that get thrown away (around Tampa,
// 150 nm meant ~560 planes and ~7 s per fetch to keep 100). After each fetch
// the request radius is trimmed to a little beyond the farthest plane kept,
// and widened again whenever the list comes back short of full.
static uint16_t fetchRadius = 0;  // 0 = the full radius from the settings
static float fetchRadiusLat = NAN, fetchRadiusLon = NAN;

static int currentFetchRadius() {
  if (settings.lat != fetchRadiusLat || settings.lon != fetchRadiusLon) {
    fetchRadius = 0;  // moved: measure again from the full radius
    fetchRadiusLat = settings.lat;
    fetchRadiusLon = settings.lon;
  }
  if (fetchRadius == 0 || fetchRadius >= settings.radiusNm) return settings.radiusNm;
  return fetchRadius;
}

static void adjustFetchRadius(const AircraftList& l, int asked) {
  int full = settings.radiusNm;
  int next;
  if (l.count >= MAX_AIRCRAFT) {
    float far = l.ac[l.count - 1].distNm;  // the list is sorted nearest first
    next = (int)(far * 1.25f) + 5;         // margin for planes flying in
  } else {
    next = asked * 3 / 2 + 10;             // list not full: there may be more further out
  }
  if (next < 10) next = 10;
  if (l.count >= MAX_AIRCRAFT && asked < full && abs(next - asked) * 8 <= asked) return;  // close enough: keep it
  fetchRadius = next >= full ? 0 : next;
  if (next < full && next != asked)
    Serial.printf("[net] next fetch radius %d nm (of %d)\n", next, full);
}

// Data sources to try, in order: the one in use (the configured one, or a
// backup while that is resting after a failure), then the others.
static int8_t backupIdx = -1;      // index into the candidate list while on a backup
static uint32_t backupUntil = 0;

static int fetchCandidates(const char* out[3]) {
  int n = 0;
  out[n++] = settings.source;
  if (!settings.backupSource) return n;
  for (const char* b : {"adsblol", "adsbfi"})
    if (strcmp(b, settings.source) != 0 && n < 3) out[n++] = b;
  return n;
}

static const char* sourceLabel(const char* s) {
  if (!strncmp(s, "http", 4)) return "your receiver";
  if (!strcmp(s, "adsbfi")) return "adsb.fi";
  if (!strcmp(s, "airplaneslive")) return "airplanes.live";
  return "adsb.lol";
}

static void describeError(int code, char* msg, size_t len) {
  if (code == HTTPC_ERROR_CONNECTION_REFUSED)  // DNS, TCP or TLS setup failed
    snprintf(msg, len, "No connect, %uK free", ESP.getMaxAllocHeap() / 1024);
  else if (code < 0) snprintf(msg, len, "%s", HTTPClient::errorToString(code).c_str());
  else if (code == 429) snprintf(msg, len, "Rate limited (429)");
  else snprintf(msg, len, "HTTP %d", code);
}

// One attempt against one source. Returns true if the list was parsed.
static bool fetchFrom(const char* source, int radius, int& code, uint16_t& seen, int& retryAfter, char* err,
                      size_t errLen) {
  char crumbText[28];
  snprintf(crumbText, sizeof(crumbText), "fetching %s", sourceLabel(source));
  diagNet(crumbText);
  char url[200];
  settingsBuildUrlFor(source, url, sizeof(url), radius);
  Serial.printf("[net] GET %s (heap %u, max block %u)\n", url, ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  Request req;
  uint32_t t0 = millis();
  code = req.get(url);
  if (code == 200) {
    uint32_t t1 = millis();
    diagNet("reading aircraft");
    const char* e = parseAircraftStream(req.stream(), work, settings.lat, settings.lon,
                                        settings.radiusNm, seen);
    if (!e) {
      Serial.printf("[net] %s: answer after %lums, read %lums\n",
                    req.reused ? "kept connection" : "new connection", t1 - t0, millis() - t1);
      return true;
    }
    strlcpy(err, e, errLen);
    return false;
  }
  describeError(code, err, errLen);
  if (code == 429) retryAfter = req.retryAfter();
  return false;
}

static void doFetch() {
  { Lock l; status.fetching = true; }
  uint32_t started = millis();
  const char* cands[3];
  int n = fetchCandidates(cands);
  if (backupIdx >= n || (int32_t)(millis() - backupUntil) >= 0) backupIdx = -1;  // rest is over

  bool ok = false;
  int code = 0, retryAfter = 0, used = -1;
  uint16_t seen = 0;
  char err[48] = "", firstErr[48] = "";
  // Start with the backup in use (if any), else the configured source.
  int order[3], m = 0;
  if (backupIdx > 0) order[m++] = backupIdx;
  for (int i = 0; i < n; i++) if (i != backupIdx || backupIdx <= 0) order[m++] = i;
  const int radius = currentFetchRadius();
  for (int k = 0; k < m && !ok; k++) {
    int i = order[k];
    ok = fetchFrom(cands[i], radius, code, seen, retryAfter, err, sizeof(err));
    if (ok) used = i;
    else {
      Serial.printf("[net] %s failed: %s\n", sourceLabel(cands[i]), err);
      if (!firstErr[0]) strlcpy(firstErr, err, sizeof(firstErr));
    }
  }
  if (ok && used > 0 && backupIdx != used) {
    backupIdx = used;  // our own source failed: stay on this one for a while
    backupUntil = millis() + BACKUP_SOURCE_MIN * 60000UL;
    Serial.printf("[net] using backup source %s for %d min\n", sourceLabel(cands[used]), BACKUP_SOURCE_MIN);
  }
  if (ok && used == 0) backupIdx = -1;
  if (ok && strncmp(cands[used], "http", 4) != 0) adjustFetchRadius(work, radius);
  if (!ok) {
    setError(firstErr);
    Lock l;
    status.fetchErrors++;
    status.lastFetchErrorMs = millis();
    strlcpy(status.lastFetchError, firstErr, sizeof(status.lastFetchError));
  }

  {
    Lock l;
    strlcpy(status.source, used >= 0 ? sourceLabel(cands[used]) : "", sizeof(status.source));
    status.onBackup = ok && used > 0;
    if (status.onBackup) strlcpy(status.backupReason, firstErr, sizeof(status.backupReason));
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
    Serial.printf("[net] %u aircraft in response, %u kept, %lums (JSON workspace peak %u/%u)\n", seen,
                  work.count, millis() - started, (unsigned)parseArenaPeak(), (unsigned)parseArenaSize());
  } else {
    backoffSec = backoffSec ? min<uint32_t>(backoffSec * 2, 300) : max<uint32_t>(settings.refreshSec, 10);
    if (retryAfter > 0) backoffSec = max<uint32_t>(backoffSec, retryAfter);
    status.nextFetchMs = millis() + backoffSec * 1000UL;
    Serial.printf("[net] fetch failed: %s, retry in %lus\n", status.error, backoffSec);
  }
}

// ---------------------------------------------------------------------------
// adsbdb.com lookups (route, airframe)
// ---------------------------------------------------------------------------
static const uint32_t LOOKUP_RETRY_MS = 30000;

// Looks the callsign up on adsbdb; if that route doesn't fit where the plane
// is and where it's heading (stale callsign, or a later leg of a multi-stop
// flight), also asks hexdb.io and picks whichever leg fits best.
static void lookupRoute(const char* cs, float lat, float lon, float trk) {
  diagNet("route lookup (adsbdb)");
  uint32_t t0 = millis();
  RouteInfo r;
  memset(&r, 0, sizeof(r));
  strlcpy(r.key, cs, sizeof(r.key));

  RouteLeg legs[5];
  int n = 0, fromAdsbdb = 0;
  bool err1 = false, err2 = false;
  char url[96];
  {
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", cs);
    Request req;
    int code = req.get(url);
    r.code = code;
    if (code == 200) {
      int res = parseRouteJson(req.stream(), r);  // also fills flight number / airline
      if (res > 0) legs[n++] = {r.from, r.to};
      err1 = res < 0;
    } else {
      err1 = code != 404;  // 404 = callsign not in the database
    }
  }
  fromAdsbdb = n;

  bool known = !isnan(lat) && !isnan(lon);
  bool fits = false;
  int pick = n ? (known ? routePickLeg(legs, n, lat, lon, trk, fits) : 0) : -1;
  if (!known && n) fits = true;  // nothing to check against

  if (!fits) {
    diagNet("route lookup (hexdb)");
    snprintf(url, sizeof(url), "https://hexdb.io/api/v1/route/icao/%s", cs);
    Request req;
    int code = req.get(url);
    char route[64], codes[4][5];
    if (code == 200 && parseHexdbRoute(req.stream(), route, sizeof(route)) == 1) {
      int k = routeSplitIcao(route, codes, 4);
      for (int i = 0; i + 1 < k && n < 5; i++) {
        MapAirportInfo a, b;
        if (!mapLookupIcao(codes[i], a) || !mapLookupIcao(codes[i + 1], b)) continue;
        RouteLeg& L = legs[n++];
        memset(&L, 0, sizeof(L));
        strlcpy(L.from.code, a.code, sizeof(L.from.code));
        strlcpy(L.from.city, a.city, sizeof(L.from.city));
        L.from.lat = a.lat; L.from.lon = a.lon;
        strlcpy(L.to.code, b.code, sizeof(L.to.code));
        strlcpy(L.to.city, b.city, sizeof(L.to.city));
        L.to.lat = b.lat; L.to.lon = b.lon;
      }
      Serial.printf("[route] %s hexdb: %s\n", cs, route);
    } else {
      err2 = code != 404 && code != 200;
    }
    if (n > fromAdsbdb) pick = known ? routePickLeg(legs, n, lat, lon, trk, fits) : fromAdsbdb;
  }

  if (pick >= 0) {
    r.found = true;
    r.from = legs[pick].from;
    r.to = legs[pick].to;
    r.plausible = fits;
    strlcpy(r.via, pick < fromAdsbdb ? "adsbdb" : "hexdb", sizeof(r.via));
  } else {
    r.found = false;
    r.error = err1 && (err2 || !fits);
  }
  Serial.printf("[route] %s -> %s %s-%s via %s%s in %lu ms (heap %u)\n", cs, r.found ? "found" : "none",
                r.found ? r.from.code : "", r.found ? r.to.code : "", r.via,
                r.found && !r.plausible ? ", DOESN'T FIT the plane's path" : "", millis() - t0,
                ESP.getFreeHeap());
  r.done = true;
  r.at = millis();
  Lock l;
  routeCache[routeNext] = r;
  routeNext = (routeNext + 1) % CACHE_N;
  for (int i = 0; i < routeQueueN; i++)
    if (!strcmp(routeQueue[i].cs, cs)) {
      memmove(&routeQueue[i], &routeQueue[i + 1], sizeof(RouteReq) * (routeQueueN - i - 1));
      routeQueueN--;
      break;
    }
}

static void lookupAirframe(const char* hex) {
  diagNet("aircraft lookup");
  uint32_t t0 = millis();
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
  Serial.printf("[aircraft] %s -> %d%s in %lu ms (heap %u, max block %u)\n", hex, code,
                a.found ? "" : a.error ? " error" : " unknown", millis() - t0, ESP.getFreeHeap(),
                ESP.getMaxAllocHeap());
  a.done = true;
  a.at = millis();
  Lock l;
  frameCache[frameNext] = a;
  frameNext = (frameNext + 1) % CACHE_N;
  if (!strcmp(pendingFrame, hex)) pendingFrame[0] = 0;
}

bool netGetRoute(const char* cs, RouteInfo& out, float lat, float lon, float trackDeg) {
  if (!ENABLE_ROUTE_LOOKUP || !cs || !cs[0]) return false;
  Lock l;
  for (auto& r : routeCache) {
    if (!r.done || strcmp(r.key, cs) != 0) continue;
    if (r.error && millis() - r.at > LOOKUP_RETRY_MS) { r.done = false; break; }  // retry
    out = r;
    return true;
  }
  for (int i = 0; i < routeQueueN; i++)
    if (!strcmp(routeQueue[i].cs, cs)) return false;  // already waiting
  if (routeQueueN == (int)(sizeof(routeQueue) / sizeof(routeQueue[0]))) {  // full: drop oldest
    memmove(&routeQueue[0], &routeQueue[1], sizeof(RouteReq) * (routeQueueN - 1));
    routeQueueN--;
  }
  RouteReq& r = routeQueue[routeQueueN++];
  strlcpy(r.cs, cs, sizeof(r.cs));
  r.lat = lat;
  r.lon = lon;
  r.trk = trackDeg;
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
// WiFi drops: why, and how we get back
// ---------------------------------------------------------------------------
static volatile uint8_t dropReason = 0;
static volatile bool dropped = false;

static const char* dropReasonText(uint8_t r) {
  switch (r) {
    case 2: case 4: return "router timed us out";
    case 3: case 8: return "router let us go";
    case 15: case 204: return "password handshake failed";
    case 200: return "lost the router's signal";
    case 201: return "network not found";
    case 202: return "wrong password";
    case 203: return "router refused us";
    case 6: case 7: return "router forgot us";
    default: return "";
  }
}

static void onWifiEvent(WiFiEvent_t, WiFiEventInfo_t info) {
  dropReason = info.wifi_sta_disconnected.reason;
  dropped = true;  // recorded by the net task (not safe to lock here)
}

// Lets the ESP32's own auto-reconnect work first (calling reconnect() while it
// is mid-attempt only restarts it), then starts afresh, and as a last resort
// restarts the board.
static void handleWifiDown(uint32_t& downSince, uint32_t& lastKick) {
#ifndef BOARD_AMOLED18  // the keychain's open-WiFi finder does its own connecting
  uint32_t down = millis() - downSince;
  if (down > 10 * 60 * 1000UL) {
    settingsRestart("WiFi was down for 10 minutes");
  }
  if (down > 20000 && millis() - lastKick > 30000) {
    lastKick = millis();
    Serial.printf("[wifi] still down after %lus: reconnecting from scratch\n", down / 1000);
    WiFi.disconnect(false);
    WiFi.begin();  // saved network
  }
#endif
}

static void netTask(void*) {
  uint32_t downSince = 0, lastKick = 0;
  for (;;) {
    if (dropped) {
      dropped = false;
      uint8_t r = dropReason;
      const char* why = dropReasonText(r);
      Lock l;
      status.wifiDrops++;
      status.lastDropMs = millis();
      if (why[0]) strlcpy(status.lastDropReason, why, sizeof(status.lastDropReason));
      else snprintf(status.lastDropReason, sizeof(status.lastDropReason), "reason %u", r);
      Serial.printf("[wifi] disconnected: %s (%u), signal was %d dBm\n", status.lastDropReason, r,
                    WiFi.RSSI());
    }
    if (WiFi.status() != WL_CONNECTED) {
      dropLink();
      if (!downSince) downSince = millis();
      {
        Lock l;
        snprintf(status.error, sizeof(status.error), "WiFi lost%s%s", status.lastDropReason[0] ? ": " : "",
                 status.lastDropReason);
      }
      handleWifiDown(downSince, lastKick);
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (downSince) {
      Serial.printf("[wifi] back after %lus, signal %d dBm\n", (millis() - downSince) / 1000, WiFi.RSSI());
      downSince = 0;
      fetchNow = true;  // catch up straight away
    }
    if (fetchPaused) {  // e.g. the keychain doesn't know where it is yet
      dropLink();
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    uint32_t next;
    { Lock l; next = status.nextFetchMs; }
    int32_t late = (int32_t)(millis() - next);
    bool fetchDue = fetchNow || late >= 0;

    // Lookups go first: someone is looking at the screen, waiting for them.
    // Newest request first - that's the plane on screen now. (A fetch more
    // than 15 s overdue still goes first, so lookups can't stall the radar.)
    char cs[9] = "", hex[7];
    float pLat = NAN, pLon = NAN, pTrk = NAN;
    {
      Lock l;
      if (routeQueueN) {
        const RouteReq& r = routeQueue[routeQueueN - 1];
        strlcpy(cs, r.cs, sizeof(cs));
        pLat = r.lat;
        pLon = r.lon;
        pTrk = r.trk;
      }
      strlcpy(hex, pendingFrame, sizeof(hex));
    }
    if ((cs[0] || hex[0]) && !(fetchDue && late > 15000)) {
      if (cs[0]) lookupRoute(cs, pLat, pLon, pTrk);
      if (hex[0]) lookupAirframe(hex);
      continue;  // more waiting? those before the fetch too
    }

    if (fetchDue) {
      fetchNow = false;
      doFetch();
    }

    dropIdleLink();
    diagNet("idle");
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

static const uint32_t NET_STACK = 16384;

uint32_t netStackFree() {
  return netTaskHandle ? uxTaskGetStackHighWaterMark(netTaskHandle) : 0;
}

bool netWifiLocate(float& lat, float& lon, int32_t& accuracyM) {
  // Scan (blocking, a few seconds) and send the strongest access points.
  int n = WiFi.scanNetworks(false, false);
  if (n <= 0) {
    Serial.printf("[wifiloc] scan found nothing (%d)\n", n);
    return false;
  }
  String body;
  body.reserve(1400);
  body = "{\"considerIp\":false,\"wifiAccessPoints\":[";
  int used = 0;
  bool taken[64] = {false};
  for (int k = 0; k < 20 && k < n; k++) {
    int best = -1;  // strongest one not used yet
    for (int i = 0; i < n && i < 64; i++)
      if (!taken[i] && (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best))) best = i;
    if (best < 0) break;
    taken[best] = true;
    String ssid = WiFi.SSID(best);
    if (ssid.endsWith("_nomap")) continue;  // owner opted out of location services
    if (used++) body += ',';
    body += "{\"macAddress\":\"" + WiFi.BSSIDstr(best) + "\",\"signalStrength\":" +
            String(WiFi.RSSI(best)) + ",\"channel\":" + String(WiFi.channel(best)) + "}";
  }
  body += "]}";
  WiFi.scanDelete();
  if (used < 2) {
    Serial.println("[wifiloc] fewer than 2 usable networks");
    return false;
  }
  Request req;
  int code = req.post("https://api.beacondb.net/v1/geolocate", body);
  int r = code == 200 ? parseWifiLocJson(req.stream(), lat, lon, accuracyM) : 0;
  Serial.printf("[wifiloc] %d networks -> HTTP %d, %s\n", used, code,
                r == 1 ? "found" : "no position");
  if (r == 1) Serial.printf("[wifiloc] %.5f, %.5f +-%ld m\n", lat, lon, (long)accuracyM);
  return r == 1;
}

void netBegin() {
  mtx = xSemaphoreCreateMutex();
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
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
void netSetPaused(bool paused) { fetchPaused = paused; }
