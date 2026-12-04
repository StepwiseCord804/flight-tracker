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
#define DEFAULT_BRIGHTNESS   0      // 0 = automatic (light sensor), else 1-255
#define SHOW_MAP_DEFAULT     true   // coastlines, airports and runways on the radar

// Automatic brightness from the light sensor (LDR) on the front of the board.
// The two readings below are only starting values: calibrate on the settings
// page ("It's bright now" / "It's dark now"). Either may be the larger one.
#define PIN_LDR              34
#define LDR_DEFAULT_BRIGHT   40     // sensor reading in daylight
#define LDR_DEFAULT_DARK     900    // sensor reading in a dark room
#define AUTO_BRIGHT_MIN      10     // backlight level in the dark (0-255)
#define AUTO_BRIGHT_MAX      255    // backlight level in bright light

// Auto-zoom: fit this many of the nearest airborne planes on the radar
#define AUTOZOOM_PLANES      5

// Night clock (all but the brightness cap can be changed on the settings page)
#define DEFAULT_CLOCK_MODE   1      // 0 off, 1 at night, 2 when the sky is empty, 3 both
#define DEFAULT_CLOCK_FROM   23     // night starts (hour, 0-23)
#define DEFAULT_CLOCK_TO     7      // night ends (hour, 0-23)
#define CLOCK_MAX_BRIGHT     40     // backlight cap while the night clock is up
#define CLOCK_EMPTY_MIN      3      // "sky is empty" after this many minutes
#define CLOCK_WAKE_SEC       60     // a tap shows the radar for this long
#define NTP_SERVER_1         "pool.ntp.org"
#define NTP_SERVER_2         "time.google.com"

// Alerts (all can be changed on the settings page)
#define DEFAULT_OVERHEAD_NM      2      // "overhead" = passes within this distance
#define DEFAULT_OVERHEAD_MAX_FT  15000  // ... and below this altitude
#define ALERT_LOOKAHEAD_SEC      120    // warn this long before it passes
#define ALERT_SHOW_SEC           20     // banner time for notable-aircraft alerts
#define ALERT_REPEAT_MIN         30     // don't repeat an alert for the same plane
#define DEFAULT_RARE_TYPES \
  "A388,B748,B744,B742,A124,AN22,A3ST,A337,BLCF,B74S,C5M,IL76,MD11,DC10,A400,B52,CONC,DC3,DC6,SPIT,P51,VC10,L101"
// Types counted as helicopters (besides ADS-B category A7)
#define HELI_TYPES \
  "EC20,EC30,EC35,EC45,EC55,EC75,AS32,AS50,AS55,AS65,H160,R22,R44,R66,B06,B407,B412,B429,B505,S76,S92,A109,A119,A139,A169,A189,BK17,NH90,H60,UH60,CH47,H47,MD52,MD60,EXPL,AS3B"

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
