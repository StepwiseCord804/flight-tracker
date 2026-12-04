#!/usr/bin/env python3
"""Builds data/mapdata.bin: coastlines, airports and runways for the radar map.

Sources (both public domain):
  - Natural Earth 1:10m coastline   https://www.naturalearthdata.com
  - OurAirports airports + runways  https://ourairports.com/data/

The output is embedded in the firmware (see platformio.ini, board_build.embed_files)
and read straight from flash, so it costs almost no RAM. Run this only to refresh
the data; the generated file is committed.

    pip install pyshp
    python3 tools/build_mapdata.py

Format (little endian, all angles in units of 1e-4 degree unless noted):

  header   "MAP2", u32 chunkCount, u32 chunkIndexOff, u32 airportCount,
           u32 airportOff, u32 runwayCount, u32 runwayOff
  chunk    i16 minLat, i16 minLon, i16 maxLat, i16 maxLon   (units of 0.01 deg)
           u32 dataOff, u16 nPoints, u16 pad                 -> 16 bytes
  data     i32 lat, i32 lon, then (nPoints-1) x zigzag-varint dLat, dLon
  airport  i32 lat, i32 lon, char code[4], u8 kind, pad[3], char icao[4], char city[20] -> 40
           code = IATA (or ICAO if none), shown on the map; icao = for route lookups.
           kind 1 large, 2 medium (drawn on the map), 3 small with scheduled flights
           (only used to name airports in routes).
  runway   i32 lat1, i32 lon1, i32 lat2, i32 lon2                            -> 16
"""
import csv
import io
import os
import struct
import sys
import unicodedata
import urllib.request
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, ".pio", "mapdata-cache")
OUT = os.path.join(ROOT, "data", "mapdata.bin")

COAST_URL = "https://naciscdn.org/naturalearth/10m/physical/ne_10m_coastline.zip"
AIRPORTS_URL = "https://davidmegginson.github.io/ourairports-data/airports.csv"
RUNWAYS_URL = "https://davidmegginson.github.io/ourairports-data/runways.csv"

SIMPLIFY_DEG = 0.005   # Douglas-Peucker tolerance (~550 m, about a pixel at 40 nm zoom)
CHUNK_POINTS = 32       # coastline pieces, so the board can skip far-away ones
SCALE = 10000           # 1e-4 degree units


def fetch(url):
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, os.path.basename(url))
    if not os.path.exists(path):
        print("downloading", url)
        with urllib.request.urlopen(url) as r, open(path, "wb") as f:
            f.write(r.read())
    return path


def simplify(pts, tol):
    """Iterative Douglas-Peucker."""
    if len(pts) < 3:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    tol2 = tol * tol
    while stack:
        a, b = stack.pop()
        ax, ay = pts[a]
        bx, by = pts[b]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        best, bi = -1.0, -1
        for i in range(a + 1, b):
            px, py = pts[i]
            if l2 == 0:
                d = (px - ax) ** 2 + (py - ay) ** 2
            else:
                t = ((px - ax) * dx + (py - ay) * dy) / l2
                t = max(0.0, min(1.0, t))
                d = (px - ax - t * dx) ** 2 + (py - ay - t * dy) ** 2
            if d > best:
                best, bi = d, i
        if best > tol2:
            keep[bi] = True
            stack.append((a, bi))
            stack.append((bi, b))
    return [p for p, k in zip(pts, keep) if k]


def zigzag_varint(v):
    z = (v << 1) ^ (v >> 31)
    z &= 0xFFFFFFFF
    out = bytearray()
    while True:
        b = z & 0x7F
        z >>= 7
        if z:
            out.append(b | 0x80)
        else:
            out.append(b)
            return out


def coast_chunks():
    import shapefile  # pyshp

    z = zipfile.ZipFile(fetch(COAST_URL))
    base = [n[:-4] for n in z.namelist() if n.endswith(".shp")][0]
    r = shapefile.Reader(shp=io.BytesIO(z.read(base + ".shp")),
                         dbf=io.BytesIO(z.read(base + ".dbf")),
                         shx=io.BytesIO(z.read(base + ".shx")))
    total_in = total_out = 0
    for shape in r.shapes():
        parts = list(shape.parts) + [len(shape.points)]
        for a, b in zip(parts, parts[1:]):
            line = [(lon, lat) for lon, lat in shape.points[a:b]]
            if max(p[1] for p in line) < -60:
                continue  # Antarctica: saves space, nobody's flight tracker is there
            total_in += len(line)
            line = simplify(line, SIMPLIFY_DEG)
            if len(line) < 2:
                continue
            total_out += len(line)
            # Split into overlapping chunks (last point of one = first of next)
            i = 0
            while i < len(line) - 1:
                yield line[i:i + CHUNK_POINTS]
                i += CHUNK_POINTS - 1
    print(f"coastline: {total_in} points -> {total_out} after simplifying")


def q(v):
    return int(round(v * SCALE))


def main():
    chunks = list(coast_chunks())

    index = bytearray()
    data = bytearray()
    for ch in chunks:
        lats = [p[1] for p in ch]
        lons = [p[0] for p in ch]
        off = len(data)
        plat, plon = q(ch[0][1]), q(ch[0][0])
        data += struct.pack("<ii", plat, plon)
        for lon, lat in ch[1:]:
            ilat, ilon = q(lat), q(lon)
            data += zigzag_varint(ilat - plat) + zigzag_varint(ilon - plon)
            plat, plon = ilat, ilon
        index += struct.pack("<hhhhIHH",
                             int(min(lats) * 100) - 1, int(min(lons) * 100) - 1,
                             int(max(lats) * 100) + 1, int(max(lons) * 100) + 1,
                             off, len(ch), 0)

    # Airports: large + medium, with IATA code if they have one
    airports = bytearray()
    kinds = {}
    n_air = 0
    with open(fetch(AIRPORTS_URL), encoding="utf-8") as f:
        for row in csv.DictReader(f):
            kind = {"large_airport": 1, "medium_airport": 2}.get(row["type"])
            if not kind and row["type"] == "small_airport" and row["scheduled_service"] == "yes":
                kind = 3
            if not kind:
                continue
            code = (row["iata_code"] or row["icao_code"] or row["ident"]).strip()[:4]
            icao = (row["icao_code"] or row["gps_code"] or row["ident"]).strip()[:4]
            if not code:
                continue
            if kind < 3:
                kinds[row["ident"]] = kind  # runways only for airports drawn on the map
            city = (row["municipality"] or row["name"]).strip()
            # The screen fonts are ASCII: "Malaga" rather than "M?laga"
            city = unicodedata.normalize("NFKD", city).encode("ascii", "ignore")[:20]
            airports += struct.pack("<ii4sB3x4s20s", q(float(row["latitude_deg"])),
                                    q(float(row["longitude_deg"])), code.encode("ascii", "replace"),
                                    kind, icao.encode("ascii", "replace"), city)
            n_air += 1

    runways = bytearray()
    n_rwy = 0
    with open(fetch(RUNWAYS_URL), encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["airport_ident"] not in kinds or row["closed"] == "1":
                continue
            try:
                la1, lo1 = float(row["le_latitude_deg"]), float(row["le_longitude_deg"])
                la2, lo2 = float(row["he_latitude_deg"]), float(row["he_longitude_deg"])
            except ValueError:
                continue  # no threshold coordinates
            runways += struct.pack("<iiii", q(la1), q(lo1), q(la2), q(lo2))
            n_rwy += 1

    header_len = 4 + 6 * 4
    index_off = header_len
    data_off = index_off + len(index)
    air_off = data_off + len(data)
    rwy_off = air_off + len(airports)
    # chunk data offsets are relative to data_off: rewrite them as absolute
    fixed = bytearray()
    for i in range(0, len(index), 16):
        a, b, c, d, off, n, pad = struct.unpack_from("<hhhhIHH", index, i)
        fixed += struct.pack("<hhhhIHH", a, b, c, d, off + data_off, n, pad)

    out = bytearray(b"MAP2")
    out += struct.pack("<IIIIII", len(chunks), index_off, n_air, air_off, n_rwy, rwy_off)
    out += fixed + data + airports + runways
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "wb") as f:
        f.write(out)
    print(f"{len(chunks)} coastline chunks, {n_air} airports, {n_rwy} runways")
    print(f"wrote {OUT}: {len(out) / 1024:.0f} KB")


if __name__ == "__main__":
    sys.exit(main())
