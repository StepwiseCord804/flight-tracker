#include "map.h"
#include <math.h>
#include <string.h>

static const int MAX_CHUNKS = 700;    // coastline pieces near home
static const int MAX_AIRPORTS = 48;
static const int MAX_RUNWAYS = 96;
static const int CHUNK_MAX_POINTS = 32;
static const int AIRPORT_REC = 40;  // bytes per airport record (MAP2)

static const uint8_t* blob = nullptr;
static uint32_t chunkIndexOff = 0, airportOff = 0, runwayOff = 0, airportTotal = 0;
static uint16_t chunkSel[MAX_CHUNKS], airportSel[MAX_AIRPORTS], runwaySel[MAX_RUNWAYS];
static uint16_t nChunks = 0, nAirports = 0, nRunways = 0;
static float homeLat, homeLon, kx;  // kx = nm per degree of longitude here

static inline uint32_t rdU32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline int32_t rdI32(const uint8_t* p) { int32_t v; memcpy(&v, p, 4); return v; }
static inline int16_t rdI16(const uint8_t* p) { int16_t v; memcpy(&v, p, 2); return v; }
static inline uint16_t rdU16(const uint8_t* p) { uint16_t v; memcpy(&v, p, 2); return v; }

static inline float dLon(float lon) {
  float d = lon - homeLon;
  if (d > 180) d -= 360;
  else if (d < -180) d += 360;
  return d;
}
static inline float toX(float lon) { return dLon(lon) * kx; }
static inline float toY(float lat) { return (lat - homeLat) * 60.0f; }

bool mapBegin(const uint8_t* b, size_t len, float lat, float lon, float radiusNm) {
  nChunks = nAirports = nRunways = 0;
  blob = nullptr;
  if (!b || len < 28 || memcmp(b, "MAP2", 4) != 0) return false;
  blob = b;
  homeLat = lat;
  homeLon = lon;
  kx = 60.0f * cosf(lat * 0.017453292f);
  if (kx < 1) kx = 1;

  uint32_t chunkCount = rdU32(b + 4);
  chunkIndexOff = rdU32(b + 8);
  uint32_t airportCount = airportTotal = rdU32(b + 12);
  airportOff = rdU32(b + 16);
  uint32_t runwayCount = rdU32(b + 20);
  runwayOff = rdU32(b + 24);

  const float r = radiusNm * 1.05f;
  const float latR = r / 60.0f, lonR = r / kx;
  // Search box in 0.01 degree units (chunk bounds are stored that way)
  const float aLat = (lat - latR) * 100, bLat = (lat + latR) * 100;
  const float aLon = (lon - lonR) * 100, bLon = (lon + lonR) * 100;

  for (uint32_t i = 0; i < chunkCount && nChunks < MAX_CHUNKS; i++) {
    const uint8_t* e = b + chunkIndexOff + i * 16;
    int16_t mnLat = rdI16(e), mnLon = rdI16(e + 2), mxLat = rdI16(e + 4), mxLon = rdI16(e + 6);
    if (mxLat < aLat || mnLat > bLat) continue;
    if (mxLon < aLon || mnLon > bLon) continue;  // (no antimeridian wrap for coastlines)
    chunkSel[nChunks++] = i;
  }
  // Airports and runways: keep the nearest ones if there are too many.
  static float dist[MAX_RUNWAYS > MAX_AIRPORTS ? MAX_RUNWAYS : MAX_AIRPORTS];
  auto keepNearest = [&](uint16_t* sel, uint16_t& n, int cap, uint32_t idx, float d2) {
    if (n < cap) { sel[n] = idx; dist[n] = d2; n++; return; }
    int far = 0;
    for (int k = 1; k < n; k++) if (dist[k] > dist[far]) far = k;
    if (d2 < dist[far]) { sel[far] = idx; dist[far] = d2; }
  };
  for (uint32_t i = 0; i < airportCount; i++) {
    const uint8_t* e = b + airportOff + i * AIRPORT_REC;
    if (e[12] > 2) continue;  // small airports: only for naming route endpoints
    float dy = toY(rdI32(e) / 1e4f);
    if (fabsf(dy) > r) continue;  // cheap reject first
    float dx = toX(rdI32(e + 4) / 1e4f), d2 = dx * dx + dy * dy;
    if (d2 <= r * r) keepNearest(airportSel, nAirports, MAX_AIRPORTS, i, d2);
  }
  for (uint32_t i = 0; i < runwayCount; i++) {
    const uint8_t* e = b + runwayOff + i * 16;
    float dy = toY(rdI32(e) / 1e4f);
    if (fabsf(dy) > r) continue;
    float dx = toX(rdI32(e + 4) / 1e4f), d2 = dx * dx + dy * dy;
    if (d2 <= r * r) keepNearest(runwaySel, nRunways, MAX_RUNWAYS, i, d2);
  }
  return true;
}

int mapCoastChunks() { return nChunks; }

MapBox mapCoastBounds(int i) {
  const uint8_t* e = blob + chunkIndexOff + chunkSel[i] * 16;
  MapBox m;
  m.y0 = toY(rdI16(e) / 100.0f);
  m.x0 = toX(rdI16(e + 2) / 100.0f);
  m.y1 = toY(rdI16(e + 4) / 100.0f);
  m.x1 = toX(rdI16(e + 6) / 100.0f);
  return m;
}

static int32_t readVarint(const uint8_t*& p) {
  uint32_t z = 0;
  int shift = 0;
  uint8_t c;
  do {
    c = *p++;
    z |= (uint32_t)(c & 0x7F) << shift;
    shift += 7;
  } while ((c & 0x80) && shift < 35);
  return (int32_t)((z >> 1) ^ (~(z & 1) + 1));  // zigzag decode
}

int mapCoastPoints(int i, float* xs, float* ys, int max) {
  const uint8_t* e = blob + chunkIndexOff + chunkSel[i] * 16;
  uint32_t off = rdU32(e + 8);
  int n = rdU16(e + 12);
  if (n > max) n = max;
  const uint8_t* p = blob + off;
  int32_t lat = rdI32(p), lon = rdI32(p + 4);
  p += 8;
  for (int k = 0; k < n; k++) {
    if (k) {
      lat += readVarint(p);
      lon += readVarint(p);
    }
    ys[k] = toY(lat / 1e4f);
    xs[k] = toX(lon / 1e4f);
  }
  return n;
}

int mapAirports() { return nAirports; }

void mapAirport(int i, float& x, float& y, char code[5], uint8_t& kind) {
  const uint8_t* e = blob + airportOff + airportSel[i] * AIRPORT_REC;
  y = toY(rdI32(e) / 1e4f);
  x = toX(rdI32(e + 4) / 1e4f);
  memcpy(code, e + 8, 4);
  code[4] = 0;
  kind = e[12];
}

int mapRunways() { return nRunways; }

void mapRunway(int i, float& x1, float& y1, float& x2, float& y2) {
  const uint8_t* e = blob + runwayOff + runwaySel[i] * 16;
  y1 = toY(rdI32(e) / 1e4f);
  x1 = toX(rdI32(e + 4) / 1e4f);
  y2 = toY(rdI32(e + 8) / 1e4f);
  x2 = toX(rdI32(e + 12) / 1e4f);
}

MapStats mapStats() {
  return {nChunks, nAirports, nRunways,
          (uint32_t)(sizeof(chunkSel) + sizeof(airportSel) + sizeof(runwaySel))};
}

bool mapLookupIcao(const char* icao, MapAirportInfo& out) {
  if (!blob || !icao || strlen(icao) != 4) return false;
  for (uint32_t i = 0; i < airportTotal; i++) {
    const uint8_t* e = blob + airportOff + i * AIRPORT_REC;
    if (memcmp(e + 16, icao, 4) != 0) continue;
    out.lat = rdI32(e) / 1e4f;
    out.lon = rdI32(e + 4) / 1e4f;
    memcpy(out.code, e + 8, 4);
    out.code[4] = 0;
    memcpy(out.city, e + 20, 20);
    out.city[20] = 0;
    return true;
  }
  return false;
}
