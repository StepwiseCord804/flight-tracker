#pragma once
// Tracker state and logic shared by every screen layout (no drawing here):
// the aircraft list, selection, zoom, follow, trails, alerts, airport events,
// detail lookups and text formatting. Each board's ui_*.cpp draws from this.
#include <Arduino.h>
#include "aircraft.h"
#include "net.h"

// ---- colours (RGB565), independent of any display library
uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b);
uint16_t hsv565(float h, float s, float v);
uint16_t scale565(uint16_t c, float f);  // darken by f (0..1)
static const uint16_t COL_DIM = 0x7BEF;
static const uint16_t COL_LIGHTGREY = 0xD69A;
static const uint16_t COL_PANEL = 0x0841;
static const uint16_t COL_RED = 0xF800;
static const uint16_t COL_YELLOW = 0xFFE0;
uint16_t altColor(const Aircraft& a);  // orange (low) -> green -> blue -> magenta (high)

// ---- shared state
extern AircraftList list;     // latest aircraft, nearest first
extern char selHex[7];        // selected aircraft (detail view)
extern Aircraft selCopy;      // its last known data
extern bool selValid;
extern uint8_t zoomIdx, zoomCount;
extern float centerDx, centerDy;  // radar centre, nm east/north of home
extern char followHex[7];         // followed plane ("" = none)
extern bool mapReady;

// ---- formatting
void fmtAlt(const Aircraft& a, char* buf, size_t len, bool commas = false);
void fmtDist(float nm, char* buf, size_t len);
void fmtDuration(float hours, char* buf, size_t len);
const char* categoryName(const char* c);
const char* sourceName(uint8_t s);
// Status line for the data feed (e.g. "12s ago", or the error) and its colour.
void statusText(char* buf, size_t len, uint16_t& col);

// ---- positions
void currentPos(const Aircraft& a, float& lat, float& lon);  // dead-reckoned to now
void offsetNm(float lat, float lon, float& dx, float& dy);   // east/north of home
float rangeNm();
void coreInitZoom();  // zoom levels that fit the fetch radius (after settingsLoad)
void autoZoomUpdate(bool now = false);
int findSelected();
int findHex(const char* hex);

// ---- follow a plane
void startFollow(const char* hex);
void stopFollow();
// Moves the radar centre to the followed plane. Returns true if following
// just stopped because the plane left the list.
bool updateFollowCenter();

// ---- trails (position history per aircraft)
static const int TRAIL_N = 8;
struct Trail {
  char hex[7];
  uint8_t n;
  uint32_t seenVer;
  int16_t x[TRAIL_N], y[TRAIL_N];  // east/north of home, 1/100 nm
};
extern Trail trails[MAX_AIRCRAFT];
extern int8_t trailOf[MAX_AIRCRAFT];  // slot for list.ac[i], or -1
void clearTrails();  // e.g. after home moved (trails are stored relative to it)

// ---- alerts
// In order of priority (a higher one replaces a lower one on screen)
enum AlertKind : uint8_t {
  AK_NONE, AK_DEPARTED, AK_LANDED, AK_OVERHEAD, AK_HELI, AK_RARE, AK_UFO, AK_MILITARY, AK_EMERGENCY
};
struct ActiveAlert {
  char hex[7];
  AlertKind kind;
  uint32_t until;
  bool fixed;           // text set when raised (the plane may have left the list)
  char l1[48], l2[64];
};
extern ActiveAlert alert;
uint16_t alertColor(AlertKind k);
const char* alertName(AlertKind k);
AlertKind notableKind(const Aircraft& a);  // regardless of settings (radar marks)
// Why an aircraft counts as a UFO (something the data can't explain or
// identify), e.g. "hovering at 9,000 ft". Returns false if it doesn't.
bool ufoReason(const Aircraft& a, char* buf, size_t len);
bool alertEnabled(AlertKind k);
bool closestApproach(const Aircraft& a, float& secs, float& nm);
// Two lines describing the active alert. Returns false if there is none.
bool alertText(char* l1, size_t n1, char* l2, size_t n2);

// ---- detail lookups
struct DetailInfo {
  bool live;
  bool haveRoute, haveFrame;
  RouteInfo route;
  AirframeInfo frame;
};
void gatherDetail(DetailInfo& d);  // refreshes selCopy, queues/collects lookups

// ---- once per loop
struct CoreUpdate {
  bool fresh;          // new aircraft data arrived
  bool alertChanged;   // an alert started or ended
  bool followStopped;  // the followed plane left
};
CoreUpdate coreUpdate();
