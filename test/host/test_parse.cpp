// Host test for parse.cpp:  ./run.sh
#include <Arduino.h>
#include <string>
#include <fstream>
#include <sstream>
#include <assert.h>
#include "parse.h"
#include "bodystream.h"
#include "net.h"

// Stream over a string that sometimes pretends no data has arrived yet,
// like a real TCP socket.
class StringStream : public Stream {
 public:
  StringStream(std::string s, bool stutter) : s_(std::move(s)), stutter_(stutter) {}
  int available() override { return gap() ? 0 : (int)(s_.size() - pos_); }
  int read() override {
    if (pos_ >= s_.size() || gap()) return -1;
    return (unsigned char)s_[pos_++];
  }
  int peek() override {
    if (pos_ >= s_.size() || gap()) return -1;
    return (unsigned char)s_[pos_];
  }
 private:
  bool gap() { return stutter_ && (++calls_ % 97 == 0); }
  std::string s_;
  size_t pos_ = 0;
  bool stutter_;
  unsigned calls_ = 0;
};

// Like a WiFiClient: block reads, and sometimes nothing has arrived yet.
class StringClient : public Client {
 public:
  StringClient(std::string s) : s_(std::move(s)) {}
  int available() override { return gap() ? 0 : (int)(s_.size() - pos_); }
  int read() override {
    if (pos_ >= s_.size() || gap()) return -1;
    return (unsigned char)s_[pos_++];
  }
  int read(uint8_t* buf, size_t n) override {
    size_t k = 0;
    while (k < n && pos_ < s_.size()) buf[k++] = s_[pos_++];
    return (int)k;
  }
  int peek() override { return pos_ < s_.size() ? (unsigned char)s_[pos_] : -1; }
 private:
  bool gap() { return ++calls_ % 13 == 0; }
  std::string s_;
  size_t pos_ = 0;
  unsigned calls_ = 0;
};

static std::string slurp(const char* path) {
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static AircraftList list;

static const char* run(const std::string& json, float lat, float lon, float r, uint16_t& seen,
                       bool stutter = true) {
  StringStream s(json, stutter);
  return parseAircraftStream(s, list, lat, lon, r, seen);
}

int main(int argc, char** argv) {
  uint16_t seen;

  printf("inline readsb sample\n");
  std::string sample = R"({"ac":[
{"hex":"440bcf","type":"adsb_icao","flight":"BCS2696 ","r":"OE-LNZ","t":"B752","alt_baro":2050,"gs":173.5,"track":74.28,"baro_rate":-896,"squawk":"4427","emergency":"none","category":"A4","nav_modes":["approach","tcas"],"ias":169,"tas":172,"mach":0.264,"wd":175,"ws":20,"oat":-5,"rssi":-18.2,"nav_altitude_mcp":3008,"dbFlags":1,"lat":51.843933,"lon":-0.546199,"seen_pos":0.337,"mlat":[],"seen":0.9},
{"hex":"42594f","flight":"SQUID24 ","alt_baro":"ground","gs":20.5,"lat":51.463243,"lon":-0.473099,"seen_pos":3.2},
{"hex":"~2b0001","alt_baro":35000,"lat":51.5,"lon":-0.40,"seen":1.0,"squawk":"7700"},
{"hex":"abcdef","alt_baro":12000,"lat":55.0,"lon":-0.40},
{"hex":"123456","alt_baro":12000,"lat":51.48,"lon":-0.45,"seen_pos":120.0},
{"hex":"aaaaaa","alt_baro":5000}
],"msg":"No error","now":1764819000000,"total":6})";
  const char* e = run(sample, 51.47f, -0.4543f, 40, seen);
  CHECK(e == nullptr);
  CHECK(seen == 6);
  CHECK(list.count == 2);  // ground, out of radius, stale, no-position filtered
  if (list.count == 2) {
    CHECK(strcmp(list.ac[0].hex, "2B0001") == 0);          // nearest first, '~' stripped
    CHECK(list.ac[0].emergency);
    CHECK(strcmp(list.ac[0].label(), "2B0001") == 0);
    CHECK(strcmp(list.ac[1].callsign, "BCS2696") == 0);    // trailing spaces trimmed
    CHECK(strcmp(list.ac[1].reg, "OE-LNZ") == 0);
    CHECK(strcmp(list.ac[1].type, "B752") == 0);
    CHECK(list.ac[1].altFt == 2050 && list.ac[1].hasAlt);
    CHECK(list.ac[1].vrateFpm == -896);
    CHECK(fabsf(list.ac[1].distNm - 22.76f) < 0.3f);       // API said dst 22.759
    CHECK(fabsf(list.ac[1].bearing - 351.0f) < 1.0f);      // API said dir 351.0
    CHECK(!list.ac[1].emergency);
    CHECK(isnan(list.ac[0].gs) && isnan(list.ac[0].track));
    CHECK(list.ac[1].source == SRC_ADSB);
    CHECK(list.ac[1].navModes == (NAV_APPROACH | NAV_TCAS));
    CHECK(list.ac[1].selAltFt == 3008);
    CHECK(list.ac[1].ias == 169 && list.ac[1].tas == 172 && list.ac[1].mach1000 == 264);
    CHECK(list.ac[1].windDir == 175 && list.ac[1].windKt == 20);
    CHECK(list.ac[1].oatC == -5 && list.ac[1].rssi == -18);
    CHECK(list.ac[1].dbFlags == 1);
    CHECK(list.ac[0].selAltFt == INT32_MIN && list.ac[0].ias == -1 && list.ac[0].oatC == INT8_MIN);
  }

  printf("dump1090-fa style (spaces, \"aircraft\" key)\n");
  std::string fa = "{ \"now\" : 1.0,\n  \"messages\" : 5,\n  \"aircraft\" : [\n"
                   "    {\"hex\":\"a1b2c3\",\"flight\":\"UAL1    \",\"alt_baro\":36000,\"lat\":40.1,\"lon\":-74.0},\n"
                   "    {\"hex\":\"a1b2c4\",\"alt_baro\":3000,\"lat\":40.0,\"lon\":-74.0}\n  ]\n}\n";
  e = run(fa, 40.0f, -74.0f, 50, seen);
  CHECK(e == nullptr);
  CHECK(seen == 2 && list.count == 2);
  CHECK(list.count == 2 && strcmp(list.ac[0].hex, "A1B2C4") == 0);

  printf("empty array\n");
  e = run("{\"ac\":[],\"msg\":\"No error\"}", 0, 0, 10, seen);
  CHECK(e == nullptr && seen == 0 && list.count == 0);

  printf("error body\n");
  e = run("{\"error\":\"nope\"}", 0, 0, 10, seen, false);
  CHECK(e != nullptr);

  printf("truncated body\n");
  e = run("{\"ac\":[{\"hex\":\"abc\",\"lat\":1", 0, 0, 10, seen, false);
  CHECK(e != nullptr);

  printf("keeps nearest %d when overloaded\n", MAX_AIRCRAFT);
  std::string many = "{\"ac\":[";
  for (int i = 0; i < 300; i++) {
    char buf[128];
    // place aircraft at increasing distance, in scrambled order
    int k = (i * 37) % 300;
    snprintf(buf, sizeof(buf), "%s{\"hex\":\"%06x\",\"alt_baro\":10000,\"lat\":%.4f,\"lon\":0}",
             i ? "," : "", k, 0.01 * (k + 1));
    many += buf;
  }
  many += "]}";
  e = run(many, 0, 0, 100, seen, false);
  CHECK(e == nullptr && seen == 300 && list.count == MAX_AIRCRAFT);
  bool sorted = true, nearest = true;
  for (int i = 1; i < list.count; i++) sorted &= list.ac[i - 1].distNm <= list.ac[i].distNm;
  for (int i = 0; i < list.count; i++) nearest &= strtol(list.ac[i].hex, nullptr, 16) < MAX_AIRCRAFT;
  CHECK(sorted);
  CHECK(nearest);

  printf("chunked transfer encoding\n");
  {
    // Re-encode the inline sample as HTTP/1.1 chunks of varying size.
    std::string body = sample, enc;
    srand(42);
    for (size_t i = 0; i < body.size();) {
      size_t n = 1 + rand() % 300;
      if (i + n > body.size()) n = body.size() - i;
      char hdr[16];
      snprintf(hdr, sizeof(hdr), "%zx%s\r\n", n, (i == 0) ? ";ext=1" : "");
      enc += hdr;
      enc += body.substr(i, n);
      enc += "\r\n";
      i += n;
    }
    enc += "0\r\n\r\n";
    StringStream raw(enc, true);
    BodyStream bs(raw, true, 2000);
    e = parseAircraftStream(bs, list, 51.47f, -0.4543f, 40, seen);
    CHECK(e == nullptr);
    CHECK(seen == 6 && list.count == 2);
    CHECK(list.count == 2 && strcmp(list.ac[1].callsign, "BCS2696") == 0);

    // Whole decoded body must match byte for byte, and end cleanly.
    StringStream raw2(enc, true);
    BodyStream bs2(raw2, true, 2000);
    std::string out;
    // read() is non-blocking like a socket: retry until 200 ms of silence.
    for (uint32_t last = millis(); millis() - last < 200;) {
      int c = bs2.read();
      if (c >= 0) { out += (char)c; last = millis(); }
    }
    CHECK(out == body);

    // Not chunked: passes bytes straight through.
    StringStream raw3(body, false);
    BodyStream bs3(raw3, false, 2000);
    std::string out3;
    for (int c; (c = bs3.read()) >= 0;) out3 += (char)c;
    CHECK(out3 == body);
  }

  printf("keeping the connection open: each answer must end exactly at its end\n");
  {
    const std::string next = "HTTP/1.1 200 OK";  // start of a following answer
    auto after = [](StringStream& r) { std::string o; for (int i = 0, c; i < 400; i++) if ((c = r.read()) >= 0) o += (char)c; return o; };
    // Chunked, reader stops early (as the JSON parser does), then finish()
    StringStream a("5\r\nhello\r\n6;x=1\r\n world\r\n0\r\n\r\n" + next, true);
    BodyStream ba(a, true, 200);
    char h[4] = "";
    CHECK(ba.readBytes(h, 3) == 3 && !strcmp(h, "hel"));
    CHECK(ba.finish());
    CHECK(after(a) == next);
    // Chunked with trailer lines
    StringStream t("2\r\nok\r\n0\r\nX-A: 1\r\nX-B: 2\r\n\r\n" + next, true);
    BodyStream bt(t, true, 200);
    CHECK(bt.finish());
    CHECK(after(t) == next);
    // Known length, and an empty body
    StringStream l("hello" + next, true);
    BodyStream bl(l, false, 200, nullptr, 5);
    CHECK(bl.finish());
    CHECK(bl.read() == -1 && bl.available() == 0);
    CHECK(after(l) == next);
    StringStream z(next, true);
    BodyStream bz(z, false, 200, nullptr, 0);
    CHECK(bz.finish());
    CHECK(after(z) == next);
    // Not reusable: broken off, garbled, unknown length, too much left over
    StringStream c1("5\r\nhel", false), c2("5\r\nhello\r\n0\r\n", false), c3("zz\r\n\r\n", false),
        c4("hello", false), c5("hel", false), c6(std::string(5000, 'x'), false);
    CHECK(!BodyStream(c1, true, 50).finish(8192, 50));
    CHECK(!BodyStream(c2, true, 50).finish(8192, 50));
    CHECK(!BodyStream(c3, true, 50).finish(8192, 50));
    CHECK(!BodyStream(c4, false, 50).finish(8192, 50));
    CHECK(!BodyStream(c5, false, 50, nullptr, 5).finish(8192, 50));
    CHECK(!BodyStream(c6, false, 50, nullptr, 5000).finish(1000, 50));
  }

  printf("adsbdb route / aircraft (captured responses)\n");
  {
    RouteInfo r;
    memset(&r, 0, sizeof(r));
    StringStream rs(slurp("data/adsbdb_route.json"), true);
    BodyStream rb(rs, false, 2000);
    CHECK(parseRouteJson(rb, r) == 1);
    CHECK(strcmp(r.flight, "BA123") == 0);
    CHECK(strcmp(r.airline, "British Airways") == 0);
    CHECK(strcmp(r.radio, "SPEEDBIRD") == 0);
    CHECK(strcmp(r.from.code, "LHR") == 0 && strcmp(r.to.code, "DOH") == 0);
    CHECK(strcmp(r.from.city, "London") == 0 && strcmp(r.to.city, "Doha") == 0);
    CHECK(strcmp(r.from.name, "London Heathrow Airport") == 0);
    CHECK(fabsf(r.from.lat - 51.4706f) < 1e-3f && fabsf(r.to.lon - 51.60806f) < 1e-3f);
    printf("  route: %s %s %s -> %s (%s)\n", r.flight, r.airline, r.from.code, r.to.code, r.to.name);

    RouteInfo u;
    memset(&u, 0, sizeof(u));
    StringStream us(slurp("data/adsbdb_unknown.json"), false);
    CHECK(parseRouteJson(us, u) == 0);
    StringStream bad(std::string("{\"response\":{\"flightroute\":{"), false);
    CHECK(parseRouteJson(bad, u) == -1);

    AirframeInfo a;
    memset(&a, 0, sizeof(a));
    StringStream as(slurp("data/adsbdb_aircraft.json"), true);
    CHECK(parseAirframeJson(as, a) == 1);
    CHECK(a.maker[0] && a.model[0] && a.owner[0]);
    printf("  aircraft: %s / %s / %s / %s / %s\n", a.maker, a.model, a.icaoType, a.owner, a.country);


    float la = 0, lo = 0;
    int32_t off = 0;
    char city[32];
    StringStream g1(slurp("data/ipapi.json"), true);
    CHECK(parseGeoJson(g1, la, lo, city, sizeof(city), off) == 1);
    CHECK(la != 0 && lo != 0 && city[0] && off != INT32_MIN && off % 900 == 0);
    printf("  ipapi: %.3f %.3f %s UTC%+d s\n", la, lo, city, off);
    StringStream g2(slurp("data/ipwhois.json"), true);
    CHECK(parseGeoJson(g2, la, lo, city, sizeof(city), off) == 1);
    CHECK(off != INT32_MIN && off % 900 == 0);
    printf("  ipwho.is: %.3f %.3f %s UTC%+d s\n", la, lo, city, off);
    StringStream g3(slurp("data/ipapi_ratelimited.json"), false);
    CHECK(parseGeoJson(g3, la, lo, city, sizeof(city), off) == 0);

    int32_t acc = 0;
    StringStream w1(slurp("data/beacondb_ok.json"), true);
    CHECK(parseWifiLocJson(w1, la, lo, acc) == 1);
    CHECK(la != 0 && lo != 0 && acc > 0);
    printf("  beacondb: %.4f %.4f +-%d m\n", la, lo, acc);
    StringStream w2(slurp("data/beacondb_notfound.json"), false);
    CHECK(parseWifiLocJson(w2, la, lo, acc) == 0);
  }

  printf("big answer (600 aircraft), chunked, read in blocks\n");
  {
    std::string body = "{\"ac\":[";
    for (int i = 0; i < 600; i++) {
      char buf[200];
      int k = (i * 37) % 600;
      snprintf(buf, sizeof(buf), "%s{\"hex\":\"%06x\",\"flight\":\"TST%d \",\"alt_baro\":%d,\"gs\":400,\"track\":90,\"lat\":%.4f,\"lon\":0,\"type\":\"adsb_icao\",\"nav_modes\":[\"autopilot\"]}",
               i ? "," : "", k, k, 1000 + k * 50, 0.004 * (k + 1));
      body += buf;
    }
    body += "],\"msg\":\"No error\"}";
    std::string enc;
    srand(7);
    for (size_t i = 0; i < body.size();) {
      size_t n = 1 + rand() % 2000;
      if (i + n > body.size()) n = body.size() - i;
      char hdr[16];
      snprintf(hdr, sizeof(hdr), "%zx\r\n", n);
      enc += hdr + body.substr(i, n) + "\r\n";
      i += n;
    }
    enc += "0\r\n\r\n";
    StringClient c(enc);
    BodyStream bs(c, true, 2000, &c);
    uint32_t t0 = millis();
    e = parseAircraftStream(bs, list, 0, 0, 250, seen);
    printf("  %u bytes: %s, %u seen, %u kept, %u ms\n", (unsigned)body.size(), e ? e : "ok", seen, list.count,
           millis() - t0);
    CHECK(e == nullptr && seen == 600 && list.count == MAX_AIRCRAFT);
    printf("  JSON workspace: peak %u of %u bytes (64-bit sizes)\n", (unsigned)parseArenaPeak(),
           (unsigned)parseArenaSize());
    bool nearest = true;
    for (int i = 0; i < list.count; i++) nearest &= strtol(list.ac[i].hex, nullptr, 16) < MAX_AIRCRAFT;
    CHECK(nearest);
  }

  // Optional: real captured responses passed on the command line.
  for (int i = 1; i + 2 < argc; i += 3) {
    std::string body = slurp(argv[i]);
    float lat = atof(argv[i + 1]), lon = atof(argv[i + 2]);
    e = run(body, lat, lon, 250, seen);
    printf("%s: %s, %u in response, %u kept", argv[i], e ? e : "ok", seen, list.count);
    if (list.count) printf(", nearest %s %.1fnm", list.ac[0].label(), list.ac[0].distNm);
    printf("\n");
    CHECK(e == nullptr);
  }

  printf(failures ? "\n%d FAILURE(S)\n" : "\nALL PASSED\n", failures);
  return failures ? 1 : 0;
}
