// Host test for map.cpp against the real data/mapdata.bin.
//   ./run.sh      (also writes map previews if PREVIEW_DIR is set)
#include <Arduino.h>
#include <string>
#include <vector>
#include <fstream>
#include <iterator>
#include "map.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static bool hasAirport(const char* code) {
  for (int i = 0; i < mapAirports(); i++) {
    float x, y; char c[5]; uint8_t k;
    mapAirport(i, x, y, c, k);
    if (!strcmp(c, code)) return true;
  }
  return false;
}

static void dump(const char* path, float radius) {
  FILE* f = fopen(path, "w");
  if (!f) return;
  fprintf(f, "radius %f\n", radius);
  float xs[32], ys[32];
  for (int i = 0; i < mapCoastChunks(); i++) {
    int n = mapCoastPoints(i, xs, ys, 32);
    for (int k = 1; k < n; k++) fprintf(f, "C %f %f %f %f\n", xs[k - 1], ys[k - 1], xs[k], ys[k]);
  }
  for (int i = 0; i < mapRunways(); i++) {
    float a, b, c, d;
    mapRunway(i, a, b, c, d);
    fprintf(f, "R %f %f %f %f\n", a, b, c, d);
  }
  for (int i = 0; i < mapAirports(); i++) {
    float x, y; char c[5]; uint8_t k;
    mapAirport(i, x, y, c, k);
    fprintf(f, "A %f %f %s %d\n", x, y, c, k);
  }
  fclose(f);
}

int main() {
  std::ifstream in("../../data/mapdata.bin", std::ios::binary);
  std::vector<uint8_t> blob((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  CHECK(blob.size() > 100000);
  const char* dir = getenv("PREVIEW_DIR");

  struct Place { const char* name; float lat, lon, r; const char* mustHave; } places[] = {
      {"london", 51.47f, -0.45f, 80, "LHR"},
      {"newyork", 40.64f, -73.78f, 80, "JFK"},
      {"oslo", 59.91f, 10.75f, 80, "OSL"},
      {"sydney", -33.94f, 151.18f, 40, "SYD"},
      {"denver", 39.86f, -104.67f, 80, "DEN"},  // inland: no coastline
  };
  for (auto& p : places) {
    uint32_t t0 = millis();
    CHECK(mapBegin(blob.data(), blob.size(), p.lat, p.lon, p.r));
    MapStats s = mapStats();
    printf("%-8s %3u coast chunks, %2u airports, %2u runways (%ums)\n", p.name, s.chunks, s.airports,
           s.runways, millis() - t0);
    CHECK(hasAirport(p.mustHave));
    // Every runway end must be within the radius (plus a runway length)
    for (int i = 0; i < mapRunways(); i++) {
      float a, b, c, d;
      mapRunway(i, a, b, c, d);
      CHECK(sqrtf(a * a + b * b) < p.r * 1.06f + 3);
    }
    if (!strcmp(p.name, "denver")) CHECK(s.chunks == 0);
    else CHECK(s.chunks > 0);
    if (dir) dump((std::string(dir) + "/" + p.name + ".txt").c_str(), p.r);
  }
  MapAirportInfo ai;
  CHECK(mapLookupIcao("LEMG", ai) && !strcmp(ai.code, "AGP") && !strcmp(ai.city, "Malaga"));
  CHECK(mapLookupIcao("WSSS", ai) && !strcmp(ai.code, "SIN") && fabsf(ai.lat - 1.35f) < 0.05f);
  CHECK(mapLookupIcao("EIKY", ai) && !strcmp(ai.code, "KIR"));  // medium
  CHECK(!mapLookupIcao("ZZZZ", ai));
  uint32_t t0 = millis();
  for (int i = 0; i < 100; i++) mapLookupIcao("ZZZZ", ai);  // worst case: full scan
  printf("icao lookup: full scan %.3f ms\n", (millis() - t0) / 100.0);
  CHECK(!mapBegin(nullptr, 0, 0, 0, 10));
  printf(failures ? "\n%d MAP FAILURE(S)\n" : "\nMAP TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}
