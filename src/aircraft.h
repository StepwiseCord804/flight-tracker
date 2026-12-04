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

  // Extra data shown on the detail pages. Not every aircraft sends all of it.
  int32_t altGeomFt;  // GPS altitude (INT32_MIN = unknown)
  int32_t selAltFt;   // altitude selected on the autopilot (INT32_MIN = unknown)
  int16_t ias, tas;   // indicated / true airspeed, kt (-1 = unknown)
  uint16_t mach1000;  // Mach x 1000 (0 = unknown)
  int16_t selHdg;     // heading selected on the autopilot (-1 = unknown)
  int16_t windDir;    // degrees (-1 = unknown)
  int16_t windKt;
  int8_t oatC;        // outside air temperature (INT8_MIN = unknown)
  int8_t rssi;        // signal strength, dBFS (0 = unknown)
  uint8_t source;     // SRC_* below
  uint8_t dbFlags;    // DBF_* below
  uint8_t navModes;   // NAV_* below

  const char* label() const {
    if (callsign[0]) return callsign;
    if (reg[0]) return reg;
    return hex;
  }
};

enum : uint8_t { SRC_OTHER, SRC_ADSB, SRC_MLAT, SRC_TISB, SRC_ADSR, SRC_MODES, SRC_ADSC };
enum : uint8_t { DBF_MILITARY = 1, DBF_INTERESTING = 2, DBF_PIA = 4, DBF_LADD = 8 };
enum : uint8_t {
  NAV_AUTOPILOT = 1, NAV_VNAV = 2, NAV_ALTHOLD = 4, NAV_APPROACH = 8, NAV_LNAV = 16, NAV_TCAS = 32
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
