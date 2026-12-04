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
  char source[16] = "";        // data source that answered last
  uint16_t fetchErrors = 0;    // failed flight-data fetches since boot
  uint32_t lastFetchErrorMs = 0;
  char lastFetchError[48] = "";
  uint16_t wifiDrops = 0;      // WiFi disconnections since boot
  uint32_t lastDropMs = 0;     // when the last one happened
  char lastDropReason[28] = "";
  bool onBackup = false;       // our own source failed, using another one
  char backupReason[48] = "";
};

struct Airport {
  char code[5];                // IATA (or ICAO if no IATA)
  char city[24];
  char name[44];
  float lat, lon;              // NAN if unknown
};

struct RouteInfo {
  char key[9];                 // callsign this belongs to
  bool done;                   // lookup finished
  bool found;                  // adsbdb knows this callsign
  bool error;                  // network/server problem (retried later)
  int16_t code;                // HTTP status, or negative HTTPClient error
  uint32_t at;                 // millis() of the lookup
  char flight[9];              // IATA flight number, e.g. BA123
  char airline[36];
  char radio[20];              // airline radio callsign, e.g. SPEEDBIRD
  Airport from, to;
  bool plausible;              // matches where the plane is and where it's heading
  char via[8];                 // which database it came from
};

struct AirframeInfo {
  char hex[7];
  bool done;
  bool found;
  bool error;
  int16_t code;
  uint32_t at;
  char maker[32];
  char model[32];
  char icaoType[5];
  char owner[44];
  char country[28];
};


void netBegin();
// Smallest amount of the network task's stack that has stayed unused (bytes).
uint32_t netStackFree();

// Approximate location of this internet connection (IP geolocation via
// ipapi.co, falling back to ipwho.is). Usually within a few miles.
// Blocking; call once after WiFi connects.
// More precise: scans nearby WiFi networks and asks beacondb.net where they
// are (often within tens of metres). Blocking; returns false if unknown.
bool netWifiLocate(float& lat, float& lon, int32_t& accuracyM);
// utcOffsetSec gets the local time offset (INT32_MIN if the answer had none).
bool netGeolocate(float& lat, float& lon, char* city, size_t cityLen, int32_t& utcOffsetSec);
// Copies the latest aircraft list into out if it is newer than out.version.
// Returns true if out was updated.
bool netGetAircraft(AircraftList& out);
NetStatus netGetStatus();
// Ask the network task to fetch right away.
void netFetchNow();
// Hold off fetching aircraft (e.g. until the location is known).
void netSetPaused(bool paused);

// Route / airframe lookups (api.adsbdb.com). Call repeatedly; they queue a
// lookup the first time and return the cached result once done.
// lat/lon/trackDeg: where the plane is now, used to check the route fits.
bool netGetRoute(const char* callsign, RouteInfo& out, float lat, float lon, float trackDeg);
bool netGetAirframe(const char* hex, AirframeInfo& out);
