// Compile-time defaults. Most of these can be changed at runtime from the
// WiFi setup portal (see README), so you normally don't need to edit this file.
#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// Location defaults (used until you set your own in the setup portal)
// ---------------------------------------------------------------------------
#define DEFAULT_LAT          51.4700f   // decimal degrees, north positive
#define DEFAULT_LON          -0.4543f   // decimal degrees, east positive
#define DEFAULT_RADIUS_NM    80         // how far out to fetch aircraft
#define DEFAULT_REFRESH_SEC  10         // seconds between fetches

// Data source. One of:
//   "adsblol"  -> https://api.adsb.lol       (free, no key)
//   "adsbfi"   -> https://opendata.adsb.fi   (free, no key, max 1 req/s)
//   "airplaneslive" -> https://api.airplanes.live (free, non-commercial)
//   "http://<ip>/tar1090/data/aircraft.json"  -> your own readsb/dump1090
#define DEFAULT_SOURCE       "adsblol"

// ---------------------------------------------------------------------------
// Behaviour
// ---------------------------------------------------------------------------
#define MAX_AIRCRAFT         60     // nearest N aircraft are kept (memory!)
#define SHOW_GROUND_TRAFFIC  false  // planes/vehicles reporting "ground"
#define RADAR_SWEEP          true   // rotating sweep line, planes light up as it passes
#define SWEEP_SECONDS        6      // time for one full turn of the sweep
#define SWEEP_GLOW_DEG       0      // fading glow behind the sweep (0 = none, try 60)
#define PLANE_TRAILS         true   // fading line showing where each plane has been
#define DEAD_RECKONING       true   // move planes smoothly between fetches
#define MAX_EXTRAPOLATE_SEC  90     // stop extrapolating after this long
#define STALE_AFTER_SEC      60     // drop aircraft whose position is older
#define ENABLE_ROUTE_LOOKUP  true   // origin/destination via api.adsbdb.com
#define LED_STATUS           true   // RGB LED: red = error, blue blink = fetch
#define DEFAULT_BRIGHTNESS   200    // 0-255

// Zoom levels (nautical miles) for the radar. Levels larger than the fetch
// radius are skipped automatically.
static const uint16_t ZOOM_LEVELS_NM[] = {2, 5, 10, 20, 40, 80, 150};

// ---------------------------------------------------------------------------
// Hardware: ESP32-2432S028R ("Cheap Yellow Display")
// The display pins live in platformio.ini (TFT_eSPI build flags).
// ---------------------------------------------------------------------------
#define XPT2046_IRQ   36
#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33

#define PIN_BACKLIGHT 21
#define PIN_LED_R     4    // RGB LED is active LOW
#define PIN_LED_G     16
#define PIN_LED_B     17

// Raw touch -> screen calibration (landscape). If taps land in the wrong
// place, open the serial monitor: raw values are printed on every touch.
#define TOUCH_X_MIN   200
#define TOUCH_X_MAX   3700
#define TOUCH_Y_MIN   240
#define TOUCH_Y_MAX   3800

#define SETUP_AP_NAME "FlightTracker-Setup"
// Password for the setup WiFi network (8-63 characters). Leave empty to use an
// 8-digit password unique to each board, shown on screen during setup.
#define SETUP_AP_PASSWORD ""
