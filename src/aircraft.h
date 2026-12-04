#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"

struct Aircraft {
  char hex[7];        // ICAO 24-bit address
  char callsign[9];   // trimmed, may be empty
  char reg[12];       // registration, may be empty
  char type[5];       // ICAO type designator (A20N, B738...), may be empty
  char squawk[5];
  char category[3];   // A1..A7, B1.., C1..
  float lat, lon;     // position at fetch time
  float gs;           // ground speed, knots (NAN if unknown)
  float track;        // degrees true (NAN if unknown)
  int32_t altFt;      // barometric altitude
  int16_t vrateFpm;   // vertical rate ft/min
  bool hasAlt;
  bool onGround;
  bool emergency;
  float seenPos;      // age of the position (s) when it was fetched
  uint32_t fetchedMs; // millis() when the data arrived
  float distNm;       // from home, at fetch time
  float bearing;      // from home, at fetch time

  const char* label() const {
    if (callsign[0]) return callsign;
    if (reg[0]) return reg;
    return hex;
  }
};

struct AircraftList {
  Aircraft ac[MAX_AIRCRAFT];
  uint16_t count = 0;
  uint32_t version = 0;     // increments on every successful fetch
};

namespace geo {

static constexpr float DEG2RAD = 0.017453292519943295f;
static constexpr float RAD2DEG = 57.29577951308232f;
static constexpr float EARTH_NM = 3440.065f;

inline float distanceNm(float lat1, float lon1, float lat2, float lon2) {
  float p1 = lat1 * DEG2RAD, p2 = lat2 * DEG2RAD;
  float dp = (lat2 - lat1) * DEG2RAD, dl = (lon2 - lon1) * DEG2RAD;
  float a = sinf(dp / 2) * sinf(dp / 2) + cosf(p1) * cosf(p2) * sinf(dl / 2) * sinf(dl / 2);
  return 2.0f * EARTH_NM * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

inline float bearingDeg(float lat1, float lon1, float lat2, float lon2) {
  float p1 = lat1 * DEG2RAD, p2 = lat2 * DEG2RAD, dl = (lon2 - lon1) * DEG2RAD;
  float y = sinf(dl) * cosf(p2);
  float x = cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl);
  float b = atan2f(y, x) * RAD2DEG;
  return b < 0 ? b + 360.0f : b;
}

// Flat-earth move; accurate enough for the few nm a plane covers between fetches.
inline void project(float lat, float lon, float trackDeg, float nm, float& outLat, float& outLon) {
  float t = trackDeg * DEG2RAD;
  outLat = lat + (nm * cosf(t)) / 60.0f;
  float c = cosf(lat * DEG2RAD);
  outLon = lon + (c > 0.01f ? (nm * sinf(t)) / (60.0f * c) : 0.0f);
}

inline const char* compass(float deg) {
  static const char* pts[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  int i = (int)((deg + 22.5f) / 45.0f) & 7;
  return pts[i];
}

}  // namespace geo
