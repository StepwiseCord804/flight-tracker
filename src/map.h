#pragma once
#include <Arduino.h>

// Background map for the radar: coastlines, airports and runways, read from a
// data blob in flash (data/mapdata.bin, built by tools/build_mapdata.py).
// Only small index lists of the features near home are kept in RAM.
//
// All positions are returned as east (x) / north (y) offsets from home in
// nautical miles.

// Picks the features within radiusNm of home. Returns false if the blob is
// missing or invalid (the radar then just has no map).
bool mapBegin(const uint8_t* blob, size_t len, float homeLat, float homeLon, float radiusNm);

struct MapBox { float x0, y0, x1, y1; };

int mapCoastChunks();
MapBox mapCoastBounds(int i);
// Decodes chunk i into xs/ys (max 32 points). Returns the number of points.
int mapCoastPoints(int i, float* xs, float* ys, int max);

int mapAirports();
// kind: 1 = large, 2 = medium. code is 1-4 characters (IATA where it exists).
void mapAirport(int i, float& x, float& y, char code[5], uint8_t& kind);

int mapRunways();
void mapRunway(int i, float& x1, float& y1, float& x2, float& y2);

// Finds an airport by its 4-letter ICAO code anywhere in the world (for
// naming route endpoints). code = IATA code where it has one.
struct MapAirportInfo { float lat, lon; char code[5]; char city[21]; };
bool mapLookupIcao(const char* icao, MapAirportInfo& out);

// Totals, for the log / settings page
struct MapStats { uint16_t chunks, airports, runways; uint32_t ramBytes; };
MapStats mapStats();
