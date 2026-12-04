#pragma once
#include <Arduino.h>
#include "aircraft.h"

// Parses a readsb-style JSON document (adsb.lol / adsb.fi / airplanes.live
// "ac" array, or a local readsb/dump1090 aircraft.json "aircraft" array)
// straight from a stream, one aircraft at a time, so memory use stays small
// no matter how busy the sky is.
//
// Keeps the MAX_AIRCRAFT nearest aircraft within radiusNm of home, sorted
// nearest first. `seen` receives the number of aircraft in the response.
// Returns nullptr on success, otherwise a short error message.
const char* parseAircraftStream(Stream& s, AircraftList& out, float homeLat, float homeLon,
                                float radiusNm, uint16_t& seen);

struct RouteInfo;
struct AirframeInfo;
// adsbdb.com responses. Return 1 if found, 0 if the response says unknown,
// -1 if it couldn't be parsed. Only the parsed fields of out are touched.
int parseRouteJson(Stream& s, RouteInfo& out);
int parseAirframeJson(Stream& s, AirframeInfo& out);

// airport-data.com photo lookup (api/ac_thumb.json). Same return values.
int parsePhotoJson(Stream& s, char* url, size_t urlLen, char* by, size_t byLen);

// Copies src into dst, stripping leading/trailing spaces.
void copyTrim(char* dst, size_t len, const char* src);
