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
  char photoUrl[112];          // small thumbnail (airport-data.com), may be empty
};

enum PhotoState : uint8_t { PHOTO_NONE, PHOTO_LOADING, PHOTO_READY, PHOTO_FAILED };
// Photo error codes (besides HTTP status codes and negative HTTPClient errors)
enum : int {
  PHOTO_ERR_LOW_MEMORY = 1001,  // skipped: not enough free memory to try
  PHOTO_ERR_NO_MEMORY,          // couldn't reserve the buffer
  PHOTO_ERR_TOO_BIG,
  PHOTO_ERR_CUT_OFF,            // connection dropped part way
  PHOTO_ERR_NOT_JPEG,           // downloaded, but not a complete JPEG
  PHOTO_ERR_PROGRESSIVE,        // progressive JPEG: the board's decoder can't do those
};

void netBegin();
// Smallest amount of the network task's stack that has stayed unused (bytes).
uint32_t netStackFree();

// Approximate location of this internet connection (IP geolocation via
// ipapi.co, falling back to ipwho.is). Usually within a few miles.
// Blocking; call once after WiFi connects.
// utcOffsetSec gets the local time offset (INT32_MIN if the answer had none).
bool netGeolocate(float& lat, float& lon, char* city, size_t cityLen, int32_t& utcOffsetSec);
// (Re)starts network time with the current time zone (settingsUtcOffsetSec()).
void netSetClock();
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
// Aircraft photo (JPEG thumbnail), looked up on airport-data.com by hex, with
// fallbackUrl (adsbdb's link, may be empty) if it has none. Queues the work
// if needed; once ready, calls draw(jpeg, len) while the data stays valid.
// credit receives the photographer's name, if known.
PhotoState netPhoto(const char* hex, const char* fallbackUrl,
                    void (*draw)(const uint8_t*, size_t), int* errCode = nullptr,
                    char* credit = nullptr, size_t creditLen = 0);
