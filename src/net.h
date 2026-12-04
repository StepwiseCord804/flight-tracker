#pragma once
#include <Arduino.h>
#include "aircraft.h"

// Background network task (runs on core 0) that polls the ADS-B source and
// looks up routes, so the UI on core 1 never blocks.

struct NetStatus {
  int lastHttpCode = 0;        // last HTTP status (or negative HTTPClient error)
  uint32_t lastOkMs = 0;       // millis() of last successful fetch
  uint32_t nextFetchMs = 0;    // when the next fetch is due
  uint16_t totalSeen = 0;      // aircraft in response before filtering
  uint16_t kept = 0;           // aircraft within the radius
  bool fetching = false;
  char error[48] = "";
};

struct RouteInfo {
  char key[9];                 // callsign this belongs to
  bool done;                   // lookup finished (found or not)
  bool found;
  char airline[32];
  char fromIata[5], toIata[5];
  char fromCity[24], toCity[24];
};

struct AirframeInfo {
  char hex[7];
  bool done;
  bool found;
  char maker[24];
  char model[28];
  char owner[32];
};

void netBegin();

// Approximate location of this internet connection (IP geolocation via
// ipapi.co, falling back to ipwho.is). Usually within a few miles.
// Blocking; call once after WiFi connects.
bool netGeolocate(float& lat, float& lon, char* city, size_t cityLen);
// Copies the latest aircraft list into out if it is newer than out.version.
// Returns true if out was updated.
bool netGetAircraft(AircraftList& out);
NetStatus netGetStatus();
// Ask the network task to fetch right away.
void netFetchNow();

// Route / airframe lookups (api.adsbdb.com). Call repeatedly; they queue a
// lookup the first time and return the cached result once done.
bool netGetRoute(const char* callsign, RouteInfo& out);
bool netGetAirframe(const char* hex, AirframeInfo& out);
