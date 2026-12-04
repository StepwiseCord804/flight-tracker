#pragma once
#include "net.h"

// Route sanity checks. Free route databases map a callsign to a route, but
// callsigns get reused and multi-stop flights list several legs, so the route
// is checked against where the plane actually is and where it's heading.

struct RouteLeg {
  Airport from, to;
};

// Picks the leg the plane is most likely flying (index into legs, or -1 if
// none). plausible = the plane is close to that leg's great circle and (when
// it's well away from both airports) heading roughly towards the destination.
int routePickLeg(const RouteLeg* legs, int n, float lat, float lon, float trackDeg, bool& plausible);

// Splits "EGLL-OTHH" / "YSSY-WSSS-EGLL" into ICAO codes. Returns the count.
int routeSplitIcao(const char* route, char codes[][5], int max);
