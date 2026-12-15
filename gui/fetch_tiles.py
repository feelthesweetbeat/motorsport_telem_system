# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Pre-download satellite tiles for a trip with no internet.

The GUI fetches tiles by itself whenever there IS a connection and caches them
as it goes (see mapview.TileFetcher), so this is no longer the only way tiles
arrive - it is the deliberate version: name an area and a zoom range and have
the whole thing on disk BEFORE leaving, rather than discovering at the track
that the one corner nobody dragged over is blank.

Run it at home, with internet, for each venue you care about. It writes
tiles/{z}/{x}/{y}.png, which mapview.py then reads with no network at all.

  python fetch_tiles.py --lat 33.7536 --lon -115.3186 --km 3 --zoom 14 17
  python fetch_tiles.py --name chuckwalla          # a preset, same thing

Tiles already on disk are skipped, so re-running to extend coverage is cheap.
Be sensible about area and zoom: tile count quadruples per zoom level, and this
is someone else's tile service - it warns before large downloads.

Imagery (c) Esri, Maxar, Earthstar Geographics and the GIS User Community.
"""

import argparse
import hashlib
import math
import os
import sys
import time
import urllib.request

import numpy as np

import paths

# The one tile directory, which is also the one the GUI reads.
TILE_DIR = paths.write_dir("tiles")
URL = ("https://server.arcgisonline.com/ArcGIS/rest/services/"
       "World_Imagery/MapServer/tile/{z}/{y}/{x}")      # note: z/y/x order
USER_AGENT = "tsl_daq_gui/1.0 (offline track map cache)"

PRESETS = {
    # name: (lat, lon, radius_km, max_zoom)
    #
    # max_zoom is the highest level this service actually has IMAGERY for here,
    # probed tile by tile - not a preference. Above it the server answers HTTP
    # 200 with a flat grey square (see PLACEHOLDER_SHA256), so asking for more
    # does not fail, it fills the cache with squares that look like coverage.
    # Chuckwalla is in the desert and stops below the urban venues.
    "chuckwalla": (33.75360, -115.31860, 3.0, 19),
    "laguna_seca": (36.58630, -121.75678, 1.0, 19),
}

# The one image the service returns where it has no imagery: 256x256 of flat
# #CCCCCC, 2521 bytes. Byte-identical every time, so a content hash identifies
# it exactly - size alone is too loose, since a genuinely featureless tile
# (plain tarmac, open water) also compresses small.
#
# 1056 of these were found cached at z20 over Chuckwalla, 21% of the whole
# cache. They were worse than the gap they filled: mapview picks one zoom for
# the view, so a grey z20 tile hid the real z19 imagery underneath it.
PLACEHOLDER_SHA256 = ("9eafd300d61393184a4abc1d458564cf"
                      "d1cd9b6f9c4e9c74687045c0a0e5b858")


def is_placeholder(data):
    return hashlib.sha256(data).hexdigest() == PLACEHOLDER_SHA256


def deg_to_tile(lat, lon, zoom):
    n = 2 ** zoom
    xt = int((lon + 180.0) / 360.0 * n)
    lat_rad = math.radians(max(min(lat, 85.05112878), -85.05112878))
    yt = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return max(0, min(n - 1, xt)), max(0, min(n - 1, yt))


def bbox(lat, lon, km):
    dlat = km / 111.32
    dlon = km / (111.32 * max(math.cos(math.radians(lat)), 1e-6))
    return lat - dlat, lat + dlat, lon - dlon, lon + dlon


def tiles_for(lat, lon, km, zoom):
    lat_min, lat_max, lon_min, lon_max = bbox(lat, lon, km)
    x0, y0 = deg_to_tile(lat_max, lon_min, zoom)
    x1, y1 = deg_to_tile(lat_min, lon_max, zoom)
    return [(zoom, x, y)
            for x in range(min(x0, x1), max(x0, x1) + 1)
            for y in range(min(y0, y1), max(y0, y1) + 1)]


# Measured over the 6933 tiles in gui/tiles: mean 13.0 kB, median 13.8, p90
# 17.3, max 26.7. The estimate used to be 25 kB a tile, which overstates a
# download by about two, and an estimate that cries wolf gets ignored.
TILE_KB = 14.0


def cached(z, x, y):
    """Is this tile already on disk, in EITHER root? (see paths.read_roots)"""
    p = paths.find("tiles", os.path.join(str(z), str(x), "%d.png" % y))
    return bool(p) and os.path.getsize(p) > 0


def fetch(z, x, y):
    path = os.path.join(TILE_DIR, str(z), str(x), f"{y}.png")
    if cached(z, x, y):
        return "skip"
    os.makedirs(os.path.dirname(path), exist_ok=True)
    req = urllib.request.Request(URL.format(z=z, x=x, y=y),
                                 headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            data = resp.read()
        if not data:
            return "empty"
        if is_placeholder(data):
            # NOT written. The service has no imagery at this zoom here, and
            # caching its grey stand-in makes the map report coverage it does
            # not have - with no error anywhere to explain the grey.
            return "no-imagery"
        tmp = path + ".part"
        with open(tmp, "wb") as fh:
            fh.write(data)
        os.replace(tmp, path)          # never leave a half-written tile cached
        return "ok"
    except Exception as exc:
        return f"fail ({type(exc).__name__})"


def stitch(lat, lon, km, zoom, out_png):
    """Download the tiles for a bbox and composite them into ONE image.

    Writes out_png plus a .json sidecar holding the exact lat/lon bounds, which
    is all the map needs to anchor it. Simpler and faster to draw than hundreds
    of tiles - the catch is RAM, since the whole image is resident: RGBA bytes
    are width*height*4, so 6000x6000 is ~144 MB.
    """
    from PySide6 import QtGui                     # only needed for stitching

    lat_min, lat_max, lon_min, lon_max = bbox(lat, lon, km)
    x0, y0 = deg_to_tile(lat_max, lon_min, zoom)
    x1, y1 = deg_to_tile(lat_min, lon_max, zoom)
    xs = range(min(x0, x1), max(x0, x1) + 1)
    ys = range(min(y0, y1), max(y0, y1) + 1)
    w, h = len(xs) * 256, len(ys) * 256

    px = w * h * 4 / (1024 ** 2)
    print(f"stitched image will be {w}x{h} px (~{px:.0f} MB in RAM, "
          f"{(2*ORIGIN_M(zoom)):.2f} m/px on the ground)")
    if px > 400:
        print("that is very large; use a smaller --km or lower --zoom")
        return None

    canvas = QtGui.QImage(w, h, QtGui.QImage.Format_RGBA8888)
    canvas.fill(QtGui.QColor(20, 20, 20))
    painter = QtGui.QPainter(canvas)
    got = miss = 0
    for ix, xt in enumerate(xs):
        for iy, yt in enumerate(ys):
            if fetch(zoom, xt, yt) in ("ok", "skip"):
                p = os.path.join(TILE_DIR, str(zoom), str(xt), f"{yt}.png")
                tile = QtGui.QImage(p)
                if not tile.isNull():
                    painter.drawImage(ix * 256, iy * 256, tile)
                    got += 1
                    continue
            miss += 1
        print(f"  column {ix+1}/{len(xs)}  ok={got} missing={miss}", flush=True)
    painter.end()

    canvas.save(out_png)
    # Exact bounds of the stitched area = the outer edges of the corner tiles
    import json
    n = 2 ** zoom
    def tile_nw(xt, yt):
        lon_ = xt / n * 360.0 - 180.0
        lat_ = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * yt / n))))
        return lon_, lat_
    west, north = tile_nw(min(xs), min(ys))
    east, south = tile_nw(max(xs) + 1, max(ys) + 1)
    meta = {"zoom": zoom, "west": west, "east": east,
            "south": south, "north": north, "width": w, "height": h}
    with open(os.path.splitext(out_png)[0] + ".json", "w") as fh:
        json.dump(meta, fh, indent=2)
    print(f"wrote {out_png} and its .json bounds  ({got} tiles, {miss} missing)")
    return meta


def ORIGIN_M(zoom):
    """Ground metres per pixel at the equator for a zoom level."""
    return 40075016.686 / (256 * 2 ** zoom)


# ---------------------------------------------------------------------------
# Planning the tiles for one venue.
#
# THE SHAPE OF THE PROBLEM. A whole viewport at the deepest zoom the service
# has is thousands of tiles and hundreds of MB, nearly all of it desert nobody
# will ever look at. What is worth having at full detail is the RIBBON the car
# drives and the ground it encloses - that is where anyone zooms in, to put a
# start/finish line on a kerb or read where a trace clipped an apex. Everything
# else needs to exist only as context at the zoom the map is already showing.
#
# So the plan is two sets:
#   - every tile in the CURRENT VIEW, at the current zoom, once;
#   - the tiles that hold the centreline or the area it encloses, at every zoom
#     from the current one up to the deepest the service actually has here.
#
# Which is why the view has to contain the whole track before this runs: the
# outer context layer is the view, and a track hanging off the edge of it is a
# track with no overview tiles on one side.
# ---------------------------------------------------------------------------

# mapview clamps its own zoom choice to 22 and Esri's World Imagery runs out
# well before that over a race track - z19 at Chuckwalla, z20-21 at the
# testbed. Never a guess: probe_max_zoom() asks the server.
ZOOM_CAP = 22

# Below this, 4 pi A / L^2 says the centreline encloses no usable area and the
# interior rule is dropped - see encloses_area() for the measurements.
MIN_COMPACTNESS = 0.05


def tile_frac(lats, lons, zoom):
    """Lat/lon -> FRACTIONAL tile coordinates at this zoom.

    The natural frame for all of this. It is Web Mercator with the scale
    chosen so one unit is one tile, so tile (x, y) is exactly the unit square
    [x, x+1) x [y, y+1), a tile centre is (x + 0.5, y + 0.5), and every test
    below is plain planar geometry with no metres and no trigonometry.
    """
    n = float(2 ** zoom)
    lat = np.clip(np.asarray(lats, dtype=float), -85.05112878, 85.05112878)
    fx = (np.asarray(lons, dtype=float) + 180.0) / 360.0 * n
    fy = (1.0 - np.arcsinh(np.tan(np.radians(lat))) / np.pi) / 2.0 * n
    return fx, fy


def tiles_in_bbox(lat_min, lat_max, lon_min, lon_max, zoom):
    """Every tile touching a lat/lon box."""
    x0, y0 = deg_to_tile(lat_max, lon_min, zoom)
    x1, y1 = deg_to_tile(lat_min, lon_max, zoom)
    return {(x, y)
            for x in range(min(x0, x1), max(x0, x1) + 1)
            for y in range(min(y0, y1), max(y0, y1) + 1)}


def encloses_area(lats, lons):
    """Does this centreline close on itself and enclose anything?

    Returns (closed, compactness, area_m2, gap_m).

    Two separate questions, because a point-to-point course fails the first and
    an out-and-back hillclimb traced as a there-and-back loop fails only the
    second - its ends meet, and it still encloses nothing but a sliver.

    `compactness` is 4 pi A / L^2: exactly 1 for a circle. Measured on the real
    venues it runs 0.15 (the Sonoma esses, a fragment) to 0.56 (the testbed
    loop), against 0.025 for an out-and-back 8 m apart and 0 for a straight.
    MIN_COMPACTNESS sits between those at 0.05, and the rule is self-correcting
    at the boundary: a loop narrow enough to fail it has almost no interior
    beyond the ribbon the centreline tiles already cover, so skipping the
    interior costs nothing exactly where the test is least sure.
    """
    lat = np.asarray(lats, dtype=float)
    lon = np.asarray(lons, dtype=float)
    if lat.size < 4:
        return False, 0.0, 0.0, float("inf")
    m_lat = 111132.92 - 559.82 * math.cos(2 * math.radians(lat.mean()))
    m_lon = 111412.84 * math.cos(math.radians(lat.mean()))
    x = (lon - lon.mean()) * m_lon
    y = (lat - lat.mean()) * m_lat
    gap = float(math.hypot(x[-1] - x[0], y[-1] - y[0]))
    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    length = float(seg.sum())
    area = 0.5 * abs(float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)))
    compact = 4.0 * math.pi * area / (length * length) if length else 0.0
    closed = gap <= max(50.0, 0.02 * length)
    return closed, compact, area, gap


def has_interior(lats, lons):
    """Should the "area enclosed by the centreline" rule apply at all?

    One place, so the GUI reports the same decision it acts on. A course that
    does not come back to itself has no inside; one that comes back along its
    own line encloses a sliver that is not worth a word, let alone a zoom
    level.
    """
    closed, compact, area, gap = encloses_area(lats, lons)
    ok = closed and compact >= MIN_COMPACTNESS
    return ok, {"closed": closed, "compactness": compact, "area_m2": area,
                "gap_m": gap}


def centreline_tiles(lats, lons, zoom):
    """Tiles the centreline itself passes through.

    Densified to a tenth of a tile first. The centreline is 1 m points and the
    smallest tile here is ~8 m on the ground, so consecutive points are nearly
    always in the same tile or the next one - but a segment that clips a tile
    CORNER can have both ends outside it, and that tile would come out blank
    with a sliver of track across it. Stepping at 0.1 of a tile makes skipping
    one impossible.
    """
    fx, fy = tile_frac(lats, lons, zoom)
    fx = np.append(fx, fx[0])
    fy = np.append(fy, fy[0])
    out = set()
    d = np.hypot(np.diff(fx), np.diff(fy))
    steps = np.maximum(1, np.ceil(d / 0.1).astype(int))
    for i in range(len(d)):
        k = steps[i]
        t = np.arange(k, dtype=float) / k
        xs = fx[i] + t * (fx[i + 1] - fx[i])
        ys = fy[i] + t * (fy[i + 1] - fy[i])
        out.update(zip(xs.astype(int).tolist(), ys.astype(int).tolist()))
    return out


def interior_tiles(lats, lons, zoom):
    """Tiles whose CENTRE falls inside the closed centreline.

    A scanline, one row of tiles at a time: intersect every centreline segment
    with the row's centre latitude, sort the crossings, and the inside is the
    span between the first and second, the third and fourth, and so on. That
    is the even-odd rule, so a figure-of-eight or a crossing pit lane behaves
    sensibly instead of needing a winding convention - and the cost is rows x
    segments rather than tiles x segments, which is what makes it cheap enough
    to run for every zoom level.

    Tiles the boundary passes through are centreline_tiles()' business; a tile
    straddling the edge is in the plan either way.
    """
    fx, fy = tile_frac(lats, lons, zoom)
    x1, y1 = fx, fy
    x2, y2 = np.roll(fx, -1), np.roll(fy, -1)
    out = set()
    for yt in range(int(np.floor(fy.min())), int(np.floor(fy.max())) + 1):
        cy = yt + 0.5
        hit = ((y1 <= cy) & (y2 > cy)) | ((y2 <= cy) & (y1 > cy))
        if not hit.any():
            continue
        xs = x1[hit] + (cy - y1[hit]) * (x2[hit] - x1[hit]) / (y2[hit] - y1[hit])
        xs = np.sort(xs)
        for i in range(0, len(xs) - 1, 2):
            lo = int(math.ceil(xs[i] - 0.5))
            hi = int(math.floor(xs[i + 1] - 0.5))
            if hi >= lo:
                out.update((x, yt) for x in range(lo, hi + 1))
    return out


def probe_max_zoom(probes, z_from, z_cap=ZOOM_CAP, fetcher=None):
    """The deepest zoom this service has IMAGERY for along the track.

    ASKED, NOT ASSUMED, and this is the one part that has to touch the network
    before anything can be planned. Above its last real level the service
    answers HTTP 200 with a flat grey square, so a cache filled past that point
    looks like coverage and hides the real imagery one level down - the exact
    failure that put 1056 grey tiles at z20 over Chuckwalla.

    Probes several points along the lap and takes the SHALLOWEST answer, so the
    level in the plan is one the whole track has, not just the pit straight.
    Each probe is one tile per level and the tiles it downloads are kept.
    """
    get = fetcher or fetch
    best = None
    detail = []
    for lat, lon in probes:
        z = z_from
        while z < z_cap:
            xt, yt = deg_to_tile(lat, lon, z + 1)
            if get(z + 1, xt, yt) not in ("ok", "skip"):
                break
            z += 1
        detail.append((lat, lon, z))
        best = z if best is None else min(best, z)
    return (z_from if best is None else best), detail


def plan_offline(lats, lons, view, z_now, z_max, interior=True):
    """What to download for one venue. No network, no Qt - just the lists.

    `view` is (lat_min, lat_max, lon_min, lon_max) of the CURRENT view.

    Returns a dict with, per zoom, the tiles wanted and the subset not yet on
    disk, plus the totals the confirmation dialog has to show. Nothing here
    decides anything: the caller gets the numbers and the user gets the choice.
    """
    levels = []
    total = missing = 0
    for z in range(z_now, max(z_now, z_max) + 1):
        want = centreline_tiles(lats, lons, z)
        if interior:
            want |= interior_tiles(lats, lons, z)
        gated = len(want)
        if z == z_now:
            want |= tiles_in_bbox(*view, zoom=z)
        need = [(z, x, y) for (x, y) in sorted(want) if not cached(z, x, y)]
        levels.append({"zoom": z, "tiles": len(want), "gated": gated,
                       "missing": need})
        total += len(want)
        missing += len(need)
    return {"levels": levels, "tiles": total, "missing": missing,
            "mb": missing * TILE_KB / 1024.0,
            "z_now": z_now, "z_max": max(z_now, z_max), "interior": interior}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", choices=sorted(PRESETS), help="use a preset location")
    ap.add_argument("--lat", type=float)
    ap.add_argument("--lon", type=float)
    ap.add_argument("--km", type=float, default=3.0, help="radius in km (default 3)")
    ap.add_argument("--zoom", type=int, nargs=2, default=[14, 17],
                    metavar=("MIN", "MAX"), help="zoom range (default 14 17)")
    ap.add_argument("--yes", action="store_true", help="skip the size confirmation")
    ap.add_argument("--stitch", action="store_true",
                    help="composite into ONE georeferenced image (map.png + map.json) "
                         "instead of leaving loose tiles; uses the MAX of --zoom")
    args = ap.parse_args()

    if args.name:
        lat, lon, km, zcap = PRESETS[args.name]
        if args.km != 3.0:
            km = args.km
        if args.zoom[1] > zcap:
            print(f"{args.name} has imagery only to zoom {zcap}; capping "
                  f"(above it the service returns a flat grey placeholder)")
            args.zoom[1] = zcap
        if args.zoom[0] > args.zoom[1]:
            args.zoom[0] = args.zoom[1]
    elif args.lat is not None and args.lon is not None:
        lat, lon, km = args.lat, args.lon, args.km
    else:
        ap.error("give --name, or both --lat and --lon")

    if args.stitch:
        os.makedirs(TILE_DIR, exist_ok=True)
        out = os.path.join(os.path.dirname(TILE_DIR), "map.png")
        stitch(lat, lon, km, max(args.zoom), out)
        return

    wanted = []
    for z in range(args.zoom[0], args.zoom[1] + 1):
        wanted.extend(tiles_for(lat, lon, km, z))

    missing = [t for t in wanted
               if not os.path.exists(os.path.join(TILE_DIR, str(t[0]), str(t[1]),
                                                  f"{t[2]}.png"))]
    print(f"centre {lat:.5f}, {lon:.5f}  radius {km} km  zoom {args.zoom[0]}-{args.zoom[1]}")
    print(f"{len(wanted)} tiles in range, {len(missing)} missing "
          f"(~{len(missing) * 25 / 1024:.1f} MB to download)")
    if not missing:
        print("nothing to do - cache already covers this area")
        return
    if len(missing) > 2000 and not args.yes:
        print("that is a lot of tiles; re-run with --yes if you really want it")
        return
    if not args.yes:
        try:
            if input("proceed? [y/N] ").strip().lower() not in ("y", "yes"):
                print("aborted")
                return
        except EOFError:
            print("non-interactive; re-run with --yes")
            return

    ok = failed = absent = 0
    for i, (z, x, y) in enumerate(missing, 1):
        result = fetch(z, x, y)
        if result == "ok":
            ok += 1
        elif result == "no-imagery":
            absent += 1
        elif result != "skip":
            failed += 1
        if i % 25 == 0 or i == len(missing):
            print(f"  {i}/{len(missing)}  ok={ok} no-imagery={absent} "
                  f"failed={failed}", flush=True)
        time.sleep(0.05)        # be polite to a free service

    print(f"done: {ok} downloaded, {absent} have no imagery at that zoom, "
          f"{failed} failed -> {TILE_DIR}")
    if absent:
        print("the no-imagery ones are not a failure and will not be retried "
              "usefully - that zoom does not exist for this area")
    if failed:
        print("re-run to retry the failures (existing tiles are skipped)")


if __name__ == "__main__":
    sys.exit(main())
