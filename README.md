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
  and flight level, with a 1-minute speed vector and a trail of where they've
  been. A rotating sweep line lights each plane up as it passes.
  Drawn in full 16-bit colour and sent to the screen by DMA for smooth motion.
- **Map** – coastlines, airports and runways drawn under the radar, built into the
  firmware (no download needed). Airport codes for big airports; smaller ones appear
  when you zoom in to 20 nm or closer.
- **Alerts** – a banner on the radar (tap it to open the plane) and a coloured LED
  flash when a plane is about to pass **overhead** (green), when one **lands at or
  takes off from** a nearby airport (cyan), or for **emergencies** (red),
  **military** aircraft (blue), **rare types** such as the A380 or 747 (purple)
  and **helicopters** (yellow). Military, rare and helicopter traffic also
  get a coloured box on the radar. All of it is set up on the settings page.
- **UFO detection** – anything the data can't explain or identify gets a little
  flying saucer on the radar, a green "UFO?" banner saying why, and a white LED
  flash: drones, balloons and spacecraft (by their ADS-B category), anything
  faster than 800 kt, climbing or dropping faster than 10,000 ft/min, above
  60,000 ft or hovering high up (helicopters excepted), and airborne contacts
  with no callsign, registration or type at all (often radar-only tracks).
  Most turn out to be receiver glitches or unlisted aircraft, but you'll know
  about them first. The limits are in `src/config.h` (`UFO_*`).
- **Automatic brightness** – uses the light sensor on the front of the board.
- **Follow a plane** – hold your finger on a plane for a moment: the radar centres
  on it and moves with it, with its details in the side panel and a little house
  marking home. Tap `STOP` to go back.
- **Backup data source** – if your source fails or rate-limits, the tracker
  switches to adsb.lol / adsb.fi for 10 minutes, then tries yours again.
- **Auto-zoom** – the radar zooms to fit the five nearest planes. Tap the range in
  the side panel to switch it on or off.
- **Smooth motion** – positions are dead-reckoned between fetches, so planes glide
  instead of jumping every refresh.
- **List view** – nearest flights sorted by distance: callsign, type, altitude,
  climb/descend arrow, ground speed, distance and direction.
- **Detail view** – tap any plane for three pages (tap the page to flip):
  - **Flight**: flight number, airline, route with airport names, a progress bar,
    distance to go and time remaining, altitude, climb/descent, speed, heading,
    distance and direction from you, squawk, registration and model.
  - **Data**: airspeed, true airspeed, Mach, GPS altitude, autopilot altitude,
    heading and modes, wind, outside temperature, data source, signal, last heard.
  - **Aircraft**: registration, manufacturer, model, type code, owner, country,
    category and military flag.
- **Emergencies** – squawk 7500/7600/7700 aircraft blink red.
- **Phone-based setup** – WiFi, radius and data source are set from a captive
  portal; your location is detected automatically (or enter exact coordinates).
- **Works with your own receiver** – point it at a local `readsb`/`dump1090`/`tar1090`
  `aircraft.json` for unlimited, real-time updates.
- Zoom (2–150 nm), 4 brightness levels, RGB LED shows errors (red) and fetches (blue).

## Hardware

Any **ESP32-2432S028R** "CYD". Two variants exist, with separate firmware:

- **`cyd`**: the original, with one micro-USB port
- **`cyd2usb`**: the newer one, with micro-USB **and** USB-C ports

If the colours look inverted (the black background shows as white), flash the other one.

## Keychain version (Waveshare ESP32-S3-Touch-AMOLED-1.8)

A separate build for Waveshare's tiny 1.8" AMOLED touch board, made to be
carried around:

- **Radar only.** The 8 nearest planes each get their own colour (with a trail
  and callsign in that colour); others are small grey dots. It zooms itself.
- **Tap the screen** for a list of those planes' routes, each with its colour
  dot: callsign, `LHR > DOH`, cities, type and altitude. Tap again (or wait 30 s)
  for the radar.
- **Sweep and pings:** a sweep line turns every 6 s; each plane lights up with a
  ring as it passes.
- **Battery gauge** at the top: percentage, green/yellow/red, a "+" while
  charging ("USB" if no battery is fitted).
- **Screen sleeps after 60 s** without a touch, and the tracker goes into
  **pocket mode** to save battery: planes every 60 s instead of 10 s, a slower
  processor, WiFi dozing between fetches, and fewer background checks. The next
  touch (or the PWR button) wakes the screen and fetches fresh planes straight
  away.
- **Deep sleep after 15 minutes** in pocket mode: everything switches off
  (standby well under 1 mA, so days rather than hours). **Touch the screen to
  wake it**; it restarts, shows the map where it was at once and tries the last
  WiFi network first, so planes appear within a few seconds. A long press of
  PWR (off/on) also always works.
- **Nothing to set up.** It looks for **open WiFi networks** by itself, tries
  the strongest first, checks the network really reaches the internet (skipping
  ones with a login page), and moves on if it stops working. Where it is comes
  from the nearby WiFi networks, re-checked every few minutes, so the radar
  follows you.
- **Locked down:** no settings page, no setup hotspot, no web server, nothing
  advertised on the network – the board only makes outgoing connections to
  fetch flight data. Nothing is saved to the board.

Things to know:

- Most public WiFi (cafés, trains, airports) needs you to accept a login page
  first; the keychain can't, so it skips those. Truly open networks are less
  common than they used to be.
- Only use networks you're allowed to use: connecting to someone's private
  network that happens to be open can be illegal in some places.
- Both board revisions work (V1: SH8601 screen / FT3168 touch, V2: CO5300 /
  CST816); the board works out which one it is.

**Flashing:** use [`firmware/keychain.bin`](firmware/keychain.bin) at **`0x0`**
with the same web flasher as below (Chrome/Edge). If the flasher can't connect,
hold the **BOOT** button while plugging the USB cable in, then try again.
Later updates: [`firmware/keychain-update.bin`](firmware/keychain-update.bin)
at `0x10000`. From the command line: `pio run -e keychain -t upload`.

Fixed settings (radius 40 nm, brightness, how long the list stays up) are in
`src/config.h` under "Keychain build".

## Flashing

You don't need VS Code or any IDE. Pick one option.

### Before you flash: back up the original firmware (optional)

CYDs ship with a demo program. To keep a copy you can restore later, install
esptool (needs Python 3):

```bash
pip install esptool
```

With the board plugged in, read the whole 4 MB flash to a file. Replace `PORT` with
the board's port: `COM3` (or similar) on Windows, `/dev/cu.usbserial-XXXX` on macOS,
`/dev/ttyUSB0` on Linux.

```bash
esptool.py --port PORT --baud 460800 read_flash 0 0x400000 cyd-backup.bin
```

It takes about a minute. To put the original back later:

```bash
esptool.py --port PORT --baud 460800 write_flash 0x0 cyd-backup.bin
```

### Option A: from your browser (nothing to install)

Ready-built firmware is in the [`firmware/`](firmware) folder:

| Board | File |
|---|---|
| Original, one micro-USB port | [`firmware/cyd.bin`](firmware/cyd.bin) |
| Newer, micro-USB **and** USB-C ports | [`firmware/cyd2usb.bin`](firmware/cyd2usb.bin) |

1. Download the `.bin` for your board.
2. Open the official Espressif web flasher, <https://espressif.github.io/esptool-js/>,
   in **Chrome or Edge** (Firefox and Safari can't talk to USB serial ports).
3. Plug the board in, set the baud rate to `460800`, click **Connect**, and pick the
   board's serial port.
4. Under **Flash Address** enter **`0x0`**, choose the `.bin` file, and click **Program**.
5. When it finishes, **unplug the USB cable and plug it back in**. (Pressing
   **RST** doesn't always restart the board properly after flashing; the screen
   can stay blank until it's power-cycled.)

If the port doesn't show up, install the board's USB driver: most CYDs use a
[CH340](https://www.wch-ic.com/downloads/CH341SER_EXE.html) chip.
If connecting fails, hold the **BOOT** button while clicking **Connect**.

Flashing the full image this way wipes saved WiFi settings, so you'll go
through setup again. For later updates, use the update file below instead.

### Updating later without losing your settings

Every build also has a smaller **update file** that contains only the program,
not the area where WiFi and settings are stored:

| Board | Update file | Flash address |
|---|---|---|
| Original, one micro-USB port | [`firmware/cyd-update.bin`](firmware/cyd-update.bin) | **`0x10000`** |
| Newer, micro-USB **and** USB-C ports | [`firmware/cyd2usb-update.bin`](firmware/cyd2usb-update.bin) | **`0x10000`** |

Use the same web flasher as above, but enter **`0x10000`** as the Flash Address
(not `0x0`) and pick the `-update.bin` file. Don't press "Erase". After it
finishes, unplug and replug: the tracker reconnects to your WiFi with all your
settings. The settings page shows the firmware build date, so you can check the
update took.

Only use the full image (at `0x0`) for the very first install, or if the board
won't start.

### Option B: from the command line

Install the PlatformIO command-line tool (needs Python 3):

```bash
pip install platformio
```

Then, from this folder, with the board plugged in:

```bash
pio run -e cyd -t upload
```

Use `-e cyd2usb` for the two-port board. To watch the log:

```bash
pio device monitor
```

Libraries are downloaded automatically and the display driver is configured in
`platformio.ini`, so there are no files to edit. Every build also refreshes
`firmware/cyd.bin` and `firmware/cyd2usb.bin`.

## First-time setup

1. On first boot the screen shows **WiFi setup**. On your phone, join the WiFi
   network **`FlightTracker-Setup`** using the **password shown on the screen**.
   (It's 8 digits, unique to your board, and stays the same every time. To use
   your own instead, set `SETUP_AP_PASSWORD` in `src/config.h` and rebuild.)
2. A setup page opens (or browse to `http://192.168.4.1`). Tap **Configure WiFi**.
3. Pick your network, enter the password, and fill in:
   - **Latitude / Longitude**: leave both **empty** and the tracker finds your
     location automatically (see [Location](#location) below). For an exact spot,
     right-click your home in Google Maps, copy the numbers and paste them into
     Latitude (both numbers in one box is fine).
   - **Radius** in nautical miles (default 80).
   - **Refresh interval** in seconds (default 10).
   - **Source** (see below).
4. Press **Save**. The board connects and starts tracking.

## Location

With latitude and longitude left empty, the tracker works out where it is each
time it starts:

1. **Nearby WiFi networks** – it scans the networks around it and asks
   [beacondb.net](https://beacondb.net), a free, open WiFi-location database,
   where they are. Where the database knows your area this is often accurate to
   tens of metres. Only the networks' hardware addresses (BSSIDs) and signal
   strengths are sent – no names or passwords – and networks whose name ends in
   `_nomap` are skipped.
2. **Your internet connection** – if that fails, it falls back to IP
   geolocation (ipapi.co / ipwho.is), which is usually only town-level.

The settings page shows which was used and how accurate it is. For a precise
spot without the WiFi lookup, type your **address or postcode** into "Find an
address" on the settings page (searched by your phone's browser on
OpenStreetMap), or paste coordinates, then Save.

## Settings page

While the tracker is running it also serves a settings page on your home WiFi.
Open it from any phone or computer on the same network:

- **http://flighttracker.local** (works on iPhone, Mac and Windows), or
- the board's IP address, e.g. `http://192.168.1.23`. The address is shown for a
  few seconds after the board connects, and any time you **tap `FLIGHTS`** at the
  top of the radar's side panel.

The page asks you to log in. The username is **`admin`** and the password starts
out as the same 8 digits as the setup WiFi. Tapping `FLIGHTS` shows both, so if
you forget the password just look at the tracker. You can change it on the page.
(The login travels unencrypted over your home WiFi, as is normal for home devices.)

From there you can:

- change your location, radius, refresh interval and data source (saving restarts
  the tracker);
- choose which **alerts** you want, how close "overhead" is, which airports count
  as nearby for landed / took off, and your own list of rare aircraft types;
- switch the automatic backup data source on or off, and see which source is in use;
- turn the map and auto-zoom on or off, and set the brightness (or automatic);
- **calibrate the light sensor**: press "It's bright now" in daylight and "It's
  dark now" in a dark room (or with a finger over the sensor);
- see whether data is coming in, free memory, restart, change the password, or
  forget the WiFi network to run setup again.

You can still reach the setup network directly: **touch and hold the screen while
it boots**, or **press and hold anywhere for 5 seconds** while it's running.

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
[adsbdb.com](https://www.adsbdb.com). Route databases go by callsign, and
airlines reuse callsigns and run multi-stop flights, so each route is checked
against where the plane actually is and where it's heading. If adsbdb's route
doesn't fit, [hexdb.io](https://hexdb.io) is asked too and the leg that fits best
is used; if nothing fits, the route is shown in orange as "may be wrong". They are only looked up for the aircraft
you open in the detail view.

The map uses [Natural Earth](https://www.naturalearthdata.com) coastlines and
[OurAirports](https://ourairports.com/data/) airports and runways, both public
domain. To refresh them run `python3 tools/build_mapdata.py` (needs
`pip install pyshp`).

## Using it

| Where | Tap | Does |
|---|---|---|
| Radar | a plane | open its details |
| Radar | hold on a plane (~1 s) | follow it; `STOP` (in place of `LIST`) ends it |
| Radar | `+` / `-` | zoom in / out (remembered) |
| Radar | `LIST` | list view |
| Radar | `AUTO` / `%` button | brightness: automatic → 100% → 60% → 30% → 10% |
| Radar | the alert banner | open that plane |
| Radar | `FLIGHTS` (top of side panel) | show the settings page address and login |
| Radar | the range (`range 40nm` / `AUTO 40nm`) | auto-zoom on/off (`+`/`-` switch back to manual) |
| List | a row | open its details |
| List | `UP` / `DOWN` | page through the list |
| Detail | the page, or `PAGE` | flip between Flight / Data / Aircraft |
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
          │   keeps the nearest 100 (250 on the keychain), sorts by distance
          ▼
     shared list (mutex)
          ▼
core 1: UI loop ──► radar in 4 × 240×60 16-bit strips, double-buffered
                    with DMA (~30 fps) + side panel
                    list/detail screens, touch handling
```

- `src/net.cpp` – background fetch task, retry/back-off, adsbdb lookups
- `src/parse.cpp` – streaming parser for readsb-format JSON
- `src/ui.cpp` – radar (16-bit strips + DMA), list and detail screens, touch
- `src/settings.cpp` – WiFiManager portal and saved preferences
- `src/web.cpp` – settings page on the home network
- `src/map.cpp` – reads the map from flash (`data/mapdata.bin`), keeps only small
  index lists of what's near you in RAM
- `src/bodystream.h` – decodes chunked HTTP/1.1 responses for the parser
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
