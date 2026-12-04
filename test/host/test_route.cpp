// Host test for route.cpp (picking the right leg / spotting wrong routes).
#include <Arduino.h>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <iterator>
#include "route.h"
#include "map.h"
#include "parse.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static Airport ap(const char* icao) {
  Airport a;
  memset(&a, 0, sizeof(a));
  MapAirportInfo m;
  if (mapLookupIcao(icao, m)) {
    strlcpy(a.code, m.code, sizeof(a.code));
    strlcpy(a.city, m.city, sizeof(a.city));
    a.lat = m.lat;
    a.lon = m.lon;
  } else {
    a.lat = a.lon = NAN;
  }
  return a;
}

struct Case { const char* name; std::vector<std::pair<const char*, const char*>> legs; float lat, lon, trk; int want; bool ok; };

class SS : public Stream {
 public:
  SS(std::string s) : s_(s) {}
  int available() override { return s_.size() - p_; }
  int read() override { return p_ < s_.size() ? (unsigned char)s_[p_++] : -1; }
  int peek() override { return p_ < s_.size() ? (unsigned char)s_[p_] : -1; }
  std::string s_; size_t p_ = 0;
};
static std::string slurp(const char* path) { std::ifstream f(path); std::stringstream ss; ss << f.rdbuf(); return ss.str(); }

int main() {
  std::ifstream in("../../data/mapdata.bin", std::ios::binary);
  std::vector<uint8_t> blob((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  CHECK(mapBegin(blob.data(), blob.size(), 51.47f, -0.45f, 80));

  Case cases[] = {
    // QFA1 Sydney - Singapore - London: plane over the Gulf heading NW -> 2nd leg
    {"QFA1 over the Gulf", {{"YSSY", "WSSS"}, {"WSSS", "EGLL"}}, 25.3f, 55.4f, 310, 1, true},
    // ... and over north-west Australia heading NW -> 1st leg
    {"QFA1 over Australia", {{"YSSY", "WSSS"}, {"WSSS", "EGLL"}}, -15.0f, 125.0f, 320, 0, true},
    // RYR8LK: stale adsbdb route Alicante-Kerry vs hexdb Milan-Malaga, plane over
    // southern France heading SW -> Milan-Malaga
    {"RYR8LK over France", {{"LEAL", "EIKY"}, {"LIMC", "LEMG"}}, 43.6f, 3.9f, 235, 1, true},
    // On final approach (heading check skipped near airports)
    {"short final", {{"EGLL", "LEMG"}}, 36.75f, -4.35f, 120, 0, true},
    // Wrong route: BAW123 London-Doha, but the plane is over New York
    {"over the wrong city", {{"EGLL", "OTHH"}}, 40.7f, -73.9f, 90, 0, false},
    // Right line, wrong direction: London->Doha route, plane over Turkey flying NW
    {"flying the other way", {{"EGLL", "OTHH"}}, 39.0f, 32.0f, 300, 0, false},
  };
  for (auto& c : cases) {
    std::vector<RouteLeg> legs;
    for (auto& l : c.legs) legs.push_back({ap(l.first), ap(l.second)});
    bool ok = false;
    int i = routePickLeg(legs.data(), legs.size(), c.lat, c.lon, c.trk, ok);
    printf("%-22s -> leg %d %s-%s, %s\n", c.name, i, i >= 0 ? legs[i].from.code : "?",
           i >= 0 ? legs[i].to.code : "?", ok ? "plausible" : "DOESN'T FIT");
    CHECK(i == c.want);
    CHECK(ok == c.ok);
  }

  char codes[4][5];
  CHECK(routeSplitIcao("YSSY-WSSS-EGLL", codes, 4) == 3 && !strcmp(codes[2], "EGLL"));
  CHECK(routeSplitIcao("EGLL-OTHH", codes, 4) == 2);

  char route[64];
  SS h1(slurp("data/hexdb_QFA1.json"));
  CHECK(parseHexdbRoute(h1, route, sizeof(route)) == 1 && !strcmp(route, "YSSY-WSSS-EGLL"));
  SS h2(slurp("data/hexdb_notfound.json"));
  CHECK(parseHexdbRoute(h2, route, sizeof(route)) == 0);

  printf(failures ? "\n%d ROUTE FAILURE(S)\n" : "\nROUTE TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}
