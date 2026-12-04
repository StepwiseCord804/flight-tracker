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

// Copies src into dst, stripping leading/trailing spaces.
void copyTrim(char* dst, size_t len, const char* src);
