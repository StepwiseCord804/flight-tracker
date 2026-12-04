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


// IP geolocation (ipapi.co or ipwho.is). Returns 1 with lat/lon (and city,
// and utcOffsetSec if the response has it, else INT32_MIN), 0 if the
// response has no location (e.g. rate limited), -1 if it couldn't be parsed.
int parseGeoJson(Stream& s, float& lat, float& lon, char* city, size_t cityLen, int32_t& utcOffsetSec);

// WiFi positioning answer (beacondb.net, Mozilla Location Service format).
// Returns 1 with lat/lon/accuracy (metres), 0 if not found, -1 if unparseable.
int parseWifiLocJson(Stream& s, float& lat, float& lon, int32_t& accuracyM);

// hexdb.io route: {"flight":"QFA1","route":"YSSY-WSSS-EGLL",...}. Returns 1
// with the route string, 0 if there's none, -1 if unparseable.
int parseHexdbRoute(Stream& s, char* route, size_t len);

// Most of the aircraft parser's fixed JSON workspace ever used, and its size.
size_t parseArenaPeak();
size_t parseArenaSize();

// Copies src into dst, stripping leading/trailing spaces.
void copyTrim(char* dst, size_t len, const char* src);
