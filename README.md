# CYD Flight Tracker

Live aircraft around you on the **ESP32 "Cheap Yellow Display"** (ESP32-2432S028R,
2.8" 320×240 touchscreen). No API key, no extra hardware — just the board and WiFi.

Layout of the main screen:

```
┌───────────────────────────────┬────────┐
│              N                │FLIGHTS │
│        ·  ·  ·  ·  ·          │ 14     │
│     ·    BAW123 ◄──     ·     │range 40│
│   ·        350              · │NEAREST │
│  W ─────────── ✛ ─────────  E │EZY45K  │
│   ·    ▲ RYR8LK             · │3,200ft │
│     ·    120   ╲ sweep  ·     │4.1nm NE│
│        ·  ·  ·  ·  ·          │ [+][-] │
│              S                │ [LIST] │
└───────────────────────────────┴────────┘
```

## Features

- **Radar view** – planes drawn as arrows pointing along their track, coloured by
  altitude (orange = low → green → blue → magenta = high), labelled with callsign
  and flight level, with a 1-minute speed vector and a rotating sweep.
- **Smooth motion** – positions are dead-reckoned between fetches, so planes glide
  instead of jumping every refresh.
- **List view** – nearest flights sorted by distance: callsign, type, altitude,
  climb/descend arrow, ground speed, distance and direction.
- **Detail view** – tap any plane: route (e.g. `LHR → DOH`), airline, registration,
  aircraft model and owner, altitude, vertical rate, speed, track, squawk.
- **Emergencies** – squawk 7500/7600/7700 aircraft blink red.
- **Phone-based setup** – WiFi, your location, radius and data source are set from
  a captive portal; nothing to hard-code.
- **Works with your own receiver** – point it at a local `readsb`/`dump1090`/`tar1090`
  `aircraft.json` for unlimited, real-time updates.
- Zoom (2–150 nm), 4 brightness levels, RGB LED shows errors (red) and fetches (blue).

## Hardware

Any **ESP32-2432S028R** "CYD". Two variants exist:

| Board | Build env |
|---|---|
| Original, one micro-USB port | `cyd` |
| Newer, micro-USB **and** USB-C ports | `cyd2usb` |

If the colours look inverted (black background shows white), flash the other env.

## Flashing

Install [PlatformIO](https://platformio.org/install) (VS Code extension or CLI), plug
the board in, then:

```bash
pio run -e cyd -t upload
```

```bash
pio device monitor
```

All library dependencies (TFT_eSPI, XPT2046_Touchscreen, ArduinoJson, WiFiManager)
are fetched automatically and TFT_eSPI is configured from `platformio.ini` — no
`User_Setup.h` editing needed.

If upload fails to connect, hold the **BOOT** button while it says `Connecting...`.

## First-time setup

1. On first boot the screen shows **WiFi setup**. On your phone, join the WiFi
   network **`FlightTracker-Setup`**.
2. A setup page opens (or browse to `http://192.168.4.1`). Tap **Configure WiFi**.
3. Pick your network, enter the password, and fill in:
   - **Latitude / Longitude** of your home in decimal degrees
     (right-click a spot in Google Maps to copy them).
   - **Radius** in nautical miles (default 40).
   - **Refresh interval** in seconds (default 15).
   - **Source** (see below).
4. Press **Save**. The board connects and starts tracking.

To change settings later, either **touch and hold the screen while it boots**, or
**press and hold anywhere for 5 seconds** while it's running, then release.

## Data sources

| Source value | What it is |
|---|---|
| `adsblol` (default) | [adsb.lol](https://adsb.lol) – free, open data, no key |
| `adsbfi` | [adsb.fi](https://adsb.fi) open data – free, no key, max 1 request/s |
| `airplaneslive` | [airplanes.live](https://airplanes.live) – free for non-commercial use |
| `http://192.168.1.50/tar1090/data/aircraft.json` | Your own ADS-B receiver (readsb, dump1090-fa, tar1090) |

The public APIs are community-run and may rate-limit heavy use. The tracker backs
off automatically on HTTP 429 and shows the error in the side panel; if it happens
often, raise the refresh interval. A local receiver has no limits — try a 2–5 s
refresh.

Routes, airline names and aircraft models come from
[adsbdb.com](https://www.adsbdb.com) and are only looked up for the aircraft you
open in the detail view.

## Using it

| Where | Tap | Does |
|---|---|---|
| Radar | a plane | open its details |
| Radar | `+` / `-` | zoom in / out (remembered) |
| Radar | `LIST` | list view |
| Radar | `BRIGHT` | cycle backlight brightness |
| List | a row | open its details |
| List | `UP` / `DOWN` | page through the list |
| Detail | `< PREV` / `NEXT >` | step through aircraft by distance |
| Anywhere | hold 5 s | reboot into setup |

## Customising

Compile-time options live in [`src/config.h`](src/config.h): show ground traffic,
turn off the sweep or dead reckoning, maximum aircraft kept, LED behaviour, zoom
levels and touch calibration.

**Touch lands in the wrong place?** Open the serial monitor; every touch prints its
raw coordinates. Touch the four corners and put the min/max values into
`TOUCH_X_MIN`/`MAX` and `TOUCH_Y_MIN`/`MAX` in `config.h`.

## How it works

```
core 0: net task ──HTTP/HTTPS──► API / local receiver
          │   streams JSON one aircraft at a time (ArduinoJson filter),
          │   keeps the nearest 80, sorts by distance
          ▼
     shared list (mutex)
          ▼
core 1: UI loop ──► 240×240 8-bit sprite (radar, ~20 fps) + side panel
                    list/detail screens, touch handling
```

- `src/net.cpp` – background fetch task, retry/back-off, adsbdb lookups
- `src/parse.cpp` – streaming parser for readsb-format JSON
- `src/ui.cpp` – radar, list and detail screens, touch
- `src/settings.cpp` – WiFiManager portal and saved preferences
- `test/host/` – parser unit tests that run on a PC (`test/host/run.sh`)

HTTPS certificates are not verified (the data is public and read-only), which keeps
the firmware free of a CA bundle that would need updating.

## Development

```bash
pio run -e cyd
```

```bash
test/host/run.sh
```

The host test needs `g++` and uses the ArduinoJson copy PlatformIO downloads, so run
`pio run` once first. You can also pass captured API responses to it:
`test/host/run.sh response.json <lat> <lon>`.
