#include "route.h"
#include "aircraft.h"

int routePickLeg(const RouteLeg* legs, int n, float lat, float lon, float trackDeg, bool& plausible) {
  int best = -1;
  float bestScore = 1e9f;
  bool bestOk = false;
  for (int i = 0; i < n; i++) {
    const Airport& f = legs[i].from;
    const Airport& t = legs[i].to;
    if (isnan(f.lat) || isnan(t.lat)) continue;
    float total = geo::distanceNm(f.lat, f.lon, t.lat, t.lon);
    if (total < 1) continue;
    float a = geo::distanceNm(f.lat, f.lon, lat, lon);
    float b = geo::distanceNm(lat, lon, t.lat, t.lon);
    // Extra distance compared with the direct line, and how much we allow
    // (airways and departure/arrival routes are never perfectly straight).
    float detour = a + b - total;
    float allowed = 25 + total * 0.12f;
    // Heading check only when cruising: near an airport planes turn every way.
    bool cruising = !isnan(trackDeg) && a > 40 && b > 40;
    float diff = 0;
    if (cruising) {
      diff = fabsf(fmodf(trackDeg - geo::bearingDeg(lat, lon, t.lat, t.lon) + 540.0f, 360.0f) - 180.0f);
    }
    bool ok = detour <= allowed && diff < 70;
    float score = detour / allowed + diff / 90.0f + (ok ? 0 : 10);
    if (score < bestScore) {
      bestScore = score;
      best = i;
      bestOk = ok;
    }
  }
  plausible = best >= 0 && bestOk;
  return best;
}

int routeSplitIcao(const char* route, char codes[][5], int max) {
  int n = 0;
  const char* p = route;
  while (*p && n < max) {
    while (*p == '-' || *p == ' ') p++;
    int len = 0;
    while (p[len] && p[len] != '-' && p[len] != ' ') len++;
    if (len == 4) {
      memcpy(codes[n], p, 4);
      codes[n][4] = 0;
      n++;
    }
    p += len;
  }
  return n;
}
