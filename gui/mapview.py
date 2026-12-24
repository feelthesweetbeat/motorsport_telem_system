# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Satellite map view with a live GPS trace. Online or offline, either way.

Tiles are drawn from a local cache, and anything the cache does not have is
fetched in the background WHEN THERE IS A CONNECTION and written into the cache
on the way past. So at home the map is simply sharp wherever it is dragged, with
no pre-download step; at the track, with no signal, it draws what is on disk and
the fetcher quietly gives up. `fetch_tiles.py` is still there to warm the cache
deliberately before a trip, but it is no longer the only way tiles arrive.

DRAWING NEVER WAITS ON THE NETWORK. `update_tiles()` runs on every pan and zoom
and only ever touches the disk; the fetcher is a pair of background threads that
write files and ask for a redraw when they land. That is what keeps an offline
session from stalling a quarter of a second per missing tile.

Tiles are standard slippy-map/XYZ layout: tiles/{z}/{x}/{y}.png, 256px, Web
Mercator (EPSG:3857). Everything is drawn in Mercator metres so tiles and the
GPS trace share one coordinate system and pyqtgraph's pan/zoom just works.

If no tiles are cached for the area the trace still renders over a plain grid,
so a missing cache degrades rather than breaks.
"""

import hashlib
import json
import math
import os
import queue
import sys
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets

import units as un

TILE_SIZE = 256
EARTH_RADIUS = 6378137.0
ORIGIN_SHIFT = math.pi * EARTH_RADIUS          # 20037508.34

# The car's fused position, drawn beside the raw GPS path on the live map.
FUSED_COLOUR = "#FFB300"
import paths

# One tile directory, read and written: ~4200 files and 65 MB, which is why
# nothing copies them anywhere. Tiles fetched at run time land here too, so the
# cache the app reads is the cache it fills.
TILE_DIR = os.path.join(paths.bundle_dir(), "tiles")


def tile_path(z, x, y):
    """Locate one tile across both roots."""
    return paths.find("tiles", os.path.join(str(z), str(x), f"{y}.png"))

# Largest stitched map we will decode, in bytes. Qt's own ceiling is 256 MB and
# each MapView would hold its own copy, so stay well under it.
STITCH_MAX_BYTES = 192 * 1024 * 1024
_stitch_warned = False

# Esri World Imagery. Imagery (c) Esri, Maxar, Earthstar Geographics and the
# GIS User Community - keep the attribution visible when displaying it.
ATTRIBUTION = "Imagery © Esri, Maxar, Earthstar Geographics"

# ---- fetching tiles while the app is running ---------------------------------
TILE_URL = ("https://server.arcgisonline.com/ArcGIS/rest/services/"
            "World_Imagery/MapServer/tile/{z}/{y}/{x}")      # note: z/y/x order
TILE_UA = "tsl_daq_gui/1.0 (track map)"

# The one image the service returns where it has NO imagery: 256x256 of flat
# #CCCCCC, 2521 bytes, byte-identical every time. It comes back with HTTP 200,
# so without this check it caches like a real tile - 1056 of them were found at
# z20 over Chuckwalla, and they were worse than the gap they filled, because the
# view picks one zoom and a grey z20 tile hides the real z19 imagery under it.
PLACEHOLDER_SHA256 = ("9eafd300d61393184a4abc1d458564cf"
                      "d1cd9b6f9c4e9c74687045c0a0e5b858")

# Set TSL_DAQ_OFFLINE=1 to forbid the network entirely - for testing the
# trackside path, or on a metered connection.
ALLOW_NETWORK = os.environ.get("TSL_DAQ_OFFLINE", "") not in ("1", "yes", "true")

# Two workers. Enough to fill a screen of tiles in a second or two, few enough
# to stay unremarkable to a CDN; the fetcher also sleeps between requests.
_FETCH_WORKERS = 2
_FETCH_SLEEP = 0.05
# A view holds at most a few hundred tiles, and a fast drag can outrun the
# queue. Bounded so a flick across the map cannot leave thousands of stale
# requests to work through.
_QUEUE_MAX = 600


class TileFetcher(QtCore.QObject):
    """Background tile downloads, shared by every MapView in the process.

    One queue and one pair of threads for the whole app: three maps all showing
    the same track would otherwise triple the request rate for the same tiles.
    """

    arrived = QtCore.Signal()

    def __init__(self):
        super().__init__()
        self._q = queue.Queue(maxsize=_QUEUE_MAX)
        self._lock = threading.Lock()
        self._inflight = set()
        # (z, x, y) the service has told us it has no imagery for, and coarse
        # (z, x>>3, y>>3) regions where that was true at the centre. Both are
        # permanent for the session: "there is no picture here" does not change
        # minute to minute, and re-asking on every pan would be rude as well as
        # pointless.
        self.no_imagery = set()
        self.dead_regions = set()
        self._fail_streak = 0
        self._quiet_until = 0.0
        self._started = False

    # -- what the drawing code asks --------------------------------------
    def offline(self):
        return not ALLOW_NETWORK or time.time() < self._quiet_until

    def region_is_dead(self, z, x, y):
        return (z, x >> 3, y >> 3) in self.dead_regions

    def want(self, z, x, y):
        """Queue a tile unless it is pointless or already pending."""
        if self.offline() or self.region_is_dead(z, x, y):
            return False
        key = (z, x, y)
        if key in self.no_imagery:
            return False
        with self._lock:
            if key in self._inflight:
                return False
            if self._q.full():
                return False
            self._inflight.add(key)
        self._q.put(key)
        self._start()
        return True

    def pending(self):
        with self._lock:
            return len(self._inflight)

    # -- the threads ------------------------------------------------------
    def _start(self):
        if self._started:
            return
        self._started = True
        for i in range(_FETCH_WORKERS):
            t = threading.Thread(target=self._run, name="tilefetch%d" % i,
                                 daemon=True)
            t.start()

    def _run(self):
        while True:
            z, x, y = self._q.get()
            try:
                self._fetch(z, x, y)
            except Exception:
                pass                      # never let a worker die
            finally:
                with self._lock:
                    self._inflight.discard((z, x, y))
                self._q.task_done()
            time.sleep(_FETCH_SLEEP)

    def _fetch(self, z, x, y):
        if self.offline():
            return
        req = urllib.request.Request(TILE_URL.format(z=z, x=x, y=y),
                                     headers={"User-Agent": TILE_UA})
        try:
            with urllib.request.urlopen(req, timeout=12) as resp:
                data = resp.read()
        except urllib.error.HTTPError as exc:
            # 4xx is the service saying that tile does not exist, which is a
            # fact about the imagery, not a connection problem - so it must not
            # count towards the offline streak.
            if exc.code in (400, 404):
                self.no_imagery.add((z, x, y))
            return
        except Exception:
            # No connection, DNS, timeout, proxy. Back off so an offline
            # session stops trying: without this every pan re-queues a few
            # hundred tiles that will each wait 12 s to fail.
            self._fail_streak += 1
            if self._fail_streak >= 6:
                self._quiet_until = time.time() + 120.0
                self._fail_streak = 0
            return
        self._fail_streak = 0
        if not data:
            return
        if hashlib.sha256(data).hexdigest() == PLACEHOLDER_SHA256:
            # Not written. And since the service has no imagery at this zoom
            # over this area at all, remember the whole 8x8-tile region, so one
            # probe answers for a screenful instead of 400 of them.
            self.no_imagery.add((z, x, y))
            self.dead_regions.add((z, x >> 3, y >> 3))
            self.arrived.emit()            # so the view drops back a level now
            return
        # Same directory tiles are READ from - see paths.py for why there is
        # no per-user copy of anything.
        path = os.path.join(paths.write_dir("tiles"), str(z), str(x),
                            "%d.png" % y)
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = "%s.%d.part" % (path, os.getpid())
            with open(tmp, "wb") as fh:
                fh.write(data)
            os.replace(tmp, path)          # never leave a half-written tile
        except OSError:
            return
        self.arrived.emit()


_fetcher = None


def fetcher():
    global _fetcher
    if _fetcher is None:
        _fetcher = TileFetcher()
    return _fetcher


def lonlat_to_meters(lon, lat):
    """WGS84 degrees -> Web Mercator metres."""
    x = lon * ORIGIN_SHIFT / 180.0
    lat = max(min(lat, 85.05112878), -85.05112878)
    y = math.log(math.tan((90.0 + lat) * math.pi / 360.0)) / (math.pi / 180.0)
    return x, y * ORIGIN_SHIFT / 180.0


def meters_to_lonlat(x, y):
    """Web Mercator metres -> WGS84 degrees."""
    lon = x / ORIGIN_SHIFT * 180.0
    lat = y / ORIGIN_SHIFT * 180.0
    lat = 180.0 / math.pi * (2.0 * math.atan(math.exp(lat * math.pi / 180.0))
                             - math.pi / 2.0)
    return lon, lat


def zoom_for_resolution(metres_per_pixel):
    """Pick the zoom whose tile pixels are closest to screen pixels.

    Without this, zooming in just magnifies low-zoom tiles instead of loading
    finer ones - which is what made the map look low-resolution.
    """
    if metres_per_pixel <= 0:
        return 17
    z = math.log2((2.0 * ORIGIN_SHIFT) / (TILE_SIZE * metres_per_pixel))
    return int(max(0, min(22, round(z))))


def lonlat_to_meters_array(lons, lats):
    """Vectorised lon/lat -> Web Mercator metres.

    The per-point Python version is ~50x slower over a few thousand samples,
    and the trace only gets longer as a session runs.
    """
    x = np.asarray(lons, dtype=float) * (ORIGIN_SHIFT / 180.0)
    clipped = np.clip(np.asarray(lats, dtype=float), -85.05112878, 85.05112878)
    y = np.log(np.tan((90.0 + clipped) * math.pi / 360.0)) / (math.pi / 180.0)
    return x, y * (ORIGIN_SHIFT / 180.0)


def lonlat_to_tile(lon, lat, zoom):
    n = 2 ** zoom
    xt = int((lon + 180.0) / 360.0 * n)
    lat_rad = math.radians(max(min(lat, 85.05112878), -85.05112878))
    yt = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return max(0, min(n - 1, xt)), max(0, min(n - 1, yt))


def tile_bounds_meters(zoom, xt, yt):
    """Mercator extent of a tile: (xmin, ymin, xmax, ymax)."""
    n = 2 ** zoom
    span = 2 * ORIGIN_SHIFT / n
    xmin = -ORIGIN_SHIFT + xt * span
    ymax = ORIGIN_SHIFT - yt * span
    return xmin, ymax - span, xmin + span, ymax


class MapView(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self.widget = pg.PlotWidget()
        self.plot = un.plain_axes(self.widget.getPlotItem())
        self.plot.setAspectLocked(True)          # metres are metres in both axes
        self.plot.hideAxis("bottom")
        self.plot.hideAxis("left")
        self.plot.showGrid(x=True, y=True, alpha=0.15)
        layout.addWidget(self.widget)

        self._tile_items = {}      # keyed (zoom, x, y)
        self._zoom = None
        self._have_tiles = False
        self._track_xy = None
        self._stitched = None

        # Driven path, plus a marker for the latest fix
        self.track = self.plot.plot([], [], pen=pg.mkPen("#00E5FF", width=2))
        self.marker = self.plot.plot([], [], pen=None, symbol="o", symbolSize=10,
                                     symbolBrush="#FF5252", symbolPen="w")
        # The car's fused estimate of the same path. Empty unless set_fused()
        # is called, so the other tabs that use this widget are unaffected.
        self.fused = self.plot.plot([], [], pen=pg.mkPen(FUSED_COLOUR, width=2))
        self.fused_marker = self.plot.plot(
            [], [], pen=None, symbol="d", symbolSize=11,
            symbolBrush=FUSED_COLOUR, symbolPen="w")

        self.note = pg.TextItem("", color="#909090", anchor=(0, 1))
        self.plot.addItem(self.note, ignoreBounds=True)
        self._set_note(
            ("no tiles yet - fetching" if not fetcher().offline()
             else "no tiles cached and no connection - run fetch_tiles.py")
            + f"   |   {ATTRIBUTION}")

        # Reload tiles when the user pans or zooms, debounced so a drag doesn't
        # trigger a reload per mouse-move event.
        self._reload_timer = QtCore.QTimer(self)
        self._reload_timer.setSingleShot(True)
        self._reload_timer.setInterval(120)
        self._reload_timer.timeout.connect(self.update_tiles)
        self.plot.sigRangeChanged.connect(lambda *_: self._reload_timer.start())

        # A downloaded tile asks for a redraw through the SAME debounced timer
        # as a pan, so a burst of twenty arrivals costs one redraw rather than
        # twenty. The signal crosses from a worker thread to this one, which Qt
        # queues automatically.
        fetcher().arrived.connect(self._reload_timer.start)

        self.load_stitched()

    def _set_note(self, text):
        self.note.setText(text)

    def available_zooms(self):
        out = set()
        for root in paths.read_roots("tiles"):
            if not os.path.isdir(root):
                continue
            for name in os.listdir(root):
                if name.isdigit() and os.path.isdir(os.path.join(root, name)):
                    out.add(int(name))
        return sorted(out)

    def load_stitched(self):
        """Use a single georeferenced image if one has been produced.

        Simpler and faster than tiles - one ImageItem, no zoom juggling - at the
        cost of holding the whole image in RAM. Preferred when present.
        """
        png = paths.find("", "map.png")
        meta_path = paths.find("", "map.json")
        if not (png and meta_path):
            return False
        try:
            with open(meta_path) as fh:
                meta = json.load(fh)

            # Check the DECODED size before handing it to Qt. A stitched z20
            # image is small on disk but enormous in memory - 8192x8448 is
            # 264 MB as RGBA, over Qt's 256 MB default - and Qt's only reply is
            # a bare "Rejecting image as it exceeds the current allocation
            # limit" on stderr, once per MapView. The tile pyramid is the
            # better path anyway (lazy, multi-zoom), so decline clearly and
            # fall back to it.
            need = meta.get("width", 0) * meta.get("height", 0) * 4
            if need > STITCH_MAX_BYTES:
                global _stitch_warned
                if not _stitch_warned:
                    _stitch_warned = True
                    print("map.png is %.0f MB decoded (%dx%d), over the %.0f MB "
                          "budget - using map tiles instead. Re-run fetch_tiles.py "
                          "--stitch with a smaller --km/--zoom, or delete map.png."
                          % (need / 1048576.0, meta.get("width", 0),
                             meta.get("height", 0),
                             STITCH_MAX_BYTES / 1048576.0), file=sys.stderr)
                return False

            img = pg.QtGui.QImage(png)
            if img.isNull():
                return False
            arr = pg.imageToArray(img, copy=True)[:, ::-1]   # north-up
        except Exception:
            return False

        xw, yn = lonlat_to_meters(meta["west"], meta["north"])
        xe, ys_ = lonlat_to_meters(meta["east"], meta["south"])
        item = pg.ImageItem(arr)
        item.setRect(QtCore.QRectF(xw, ys_, xe - xw, yn - ys_))
        item.setZValue(-100)
        self.plot.addItem(item)
        self._stitched = item
        self._have_tiles = True
        mpp = 40075016.686 / (256 * 2 ** meta["zoom"])
        self._set_note(f"single image, zoom {meta['zoom']} "
                       f"(~{mpp:.2f} m/px)   |   {ATTRIBUTION}")
        return True

    def update_tiles(self):
        if self._stitched is not None:
            return True                 # the single image covers everything
        """Load cached tiles for the CURRENT VIEW at a zoom matching its scale.

        Driven by the view range rather than the track extent, so zooming in
        pulls in finer tiles instead of magnifying coarse ones.
        """
        zooms = self.available_zooms()
        (xlo, xhi), (ylo, yhi) = self.plot.viewRange()
        width_px = max(1, self.widget.width())
        wanted_z = zoom_for_resolution((xhi - xlo) / width_px)

        lon_min, lat_min = meters_to_lonlat(xlo, ylo)
        lon_max, lat_max = meters_to_lonlat(xhi, yhi)

        # The closest cached zoom that isn't finer than we need AND actually has
        # imagery HERE.
        #
        # A zoom directory existing says nothing about this particular place.
        # Esri's World Imagery stops at z19 over Chuckwalla and z20 over the
        # testbed, so the 20/ directory holds testbed tiles and nothing for the
        # desert - and picking z20 for Chuckwalla used to place zero tiles and
        # report "no tiles for this area" while the z19 imagery sat unused one
        # level down. Probing the view's CENTRE tile is one stat per zoom and
        # answers exactly the right question: is there a picture where the user
        # is looking?
        lon_mid = (lon_min + lon_max) / 2.0
        lat_mid = (lat_min + lat_max) / 2.0
        fetch = fetcher()

        # ASK FOR THE ZOOM WE ACTUALLY WANT, FIRST AND BY ITSELF.
        #
        # One tile answers the only question that matters about a finer level -
        # is there a picture here at all - and the answer is often no: this
        # service stops at z19 over Chuckwalla and z20 over the testbed. Probing
        # the centre costs one request; queueing the whole screen to find out
        # would cost a few hundred, and the fetcher would then mark the region
        # dead anyway.
        for z in range(wanted_z, max(-1, wanted_z - 3), -1):
            if z < 0 or fetch.region_is_dead(z, *lonlat_to_tile(lon_mid,
                                                                lat_mid, z)):
                continue
            xm, ym = lonlat_to_tile(lon_mid, lat_mid, z)
            if not tile_path(z, xm, ym):
                fetch.want(z, xm, ym)
            break

        # Then draw: the finest zoom that is ON DISK at the view's centre and no
        # finer than we need.
        #
        # A zoom DIRECTORY existing says nothing about this particular place, so
        # the test has to be the centre tile itself. Picking z20 for Chuckwalla
        # used to place zero tiles and report "no tiles for this area" while the
        # z19 imagery sat unused one level down.
        usable = sorted(set(zooms) | {wanted_z}, reverse=True)
        chosen = None
        for z in usable:
            if z > wanted_z:
                continue
            xm, ym = lonlat_to_tile(lon_mid, lat_mid, z)
            if tile_path(z, xm, ym):
                chosen = z
                break
        if chosen is None:
            # Nothing on disk covers the centre. Show the coarsest cached zoom
            # rather than giving up, so a view panned off the cached area still
            # has context while the fetcher catches up.
            if not zooms:
                return False
            chosen = min(zooms)
        coarser_only = chosen < wanted_z
        x0, y0 = lonlat_to_tile(lon_min, lat_max, chosen)
        x1, y1 = lonlat_to_tile(lon_max, lat_min, chosen)

        tiles = [(x, y) for x in range(min(x0, x1), max(x0, x1) + 1)
                 for y in range(min(y0, y1), max(y0, y1) + 1)]
        if len(tiles) > 400:            # pathological view; skip rather than stall
            return self._have_tiles

        wanted = set(tiles)

        # Queue whatever is missing at the zoom being drawn. This is the common
        # case online - drag somewhere new and it fills in - and it happens
        # BEFORE the unchanged-view early-out below, because a view that has not
        # moved is exactly the one sitting there with holes in it.
        if not fetch.offline():
            for xt, yt in tiles:
                if not tile_path(chosen, xt, yt):
                    fetch.want(chosen, xt, yt)

        current = {k[1:] for k in self._tile_items if k[0] == chosen}
        if chosen == self._zoom and wanted == current:
            return self._have_tiles     # nothing changed

        # Drop tiles from other zooms or now off-screen
        for key in list(self._tile_items):
            if key[0] != chosen or key[1:] not in wanted:
                self.plot.removeItem(self._tile_items.pop(key))
        self._zoom = chosen

        placed = len(self._tile_items)
        for xt, yt in tiles:
            if (chosen, xt, yt) in self._tile_items:
                continue
            path = tile_path(chosen, xt, yt)
            if not path:
                continue
            try:
                img = pg.QtGui.QImage(path)
                if img.isNull():
                    continue
                # imageToArray gives (width, height, 4) - col-major, which is
                # ImageItem's default axis order, so do NOT transpose it. Only
                # the Y direction needs fixing: tile row 0 is the north edge
                # while our Y axis increases northward.
                arr = pg.imageToArray(img, copy=True)[:, ::-1]
            except Exception:
                continue
            xmin, ymin, xmax, ymax = tile_bounds_meters(chosen, xt, yt)
            item = pg.ImageItem(arr)
            item.setRect(pg.QtCore.QRectF(xmin, ymin, xmax - xmin, ymax - ymin))
            item.setZValue(-100)             # always beneath the trace
            self.plot.addItem(item)
            self._tile_items[(chosen, xt, yt)] = item
            placed += 1

        self._have_tiles = placed > 0
        waiting = fetch.pending()
        if self._have_tiles:
            note = f"zoom {chosen}, {placed} tiles"
            if waiting:
                note += f", fetching {waiting}"
            elif coarser_only:
                xm, ym = lonlat_to_tile(lon_mid, lat_mid, wanted_z)
                if fetch.region_is_dead(wanted_z, xm, ym):
                    # Says "unavailable", not "run fetch_tiles.py": the finer
                    # level does not exist to be fetched, and telling someone to
                    # download imagery nobody has is worse than silence.
                    note += f" (zoom {wanted_z} unavailable for this area)"
                elif fetch.offline():
                    note += f" (zoom {wanted_z} not cached, no connection)"
            self._set_note(f"{note}   |   {ATTRIBUTION}")
        elif waiting:
            self._set_note(f"fetching {waiting} tiles   |   {ATTRIBUTION}")
        else:
            self._set_note(f"no tiles for this area   |   {ATTRIBUTION}")
        return self._have_tiles

    def set_track(self, lats, lons):
        """Update the driven path and the current-position marker."""
        if lats is None or len(lats) == 0:
            self.track.setData([], [])
            self.marker.setData([], [])
            return

        xs, ys = lonlat_to_meters_array(lons, lats)
        self.track.setData(xs, ys)
        self.marker.setData([xs[-1]], [ys[-1]])

        self._track_xy = (xs, ys)
        self.note.setPos(xs.min(), ys.min())

    def set_fused(self, lats, lons):
        """Update the fused path and its marker. Never affects the framing."""
        if lats is None or len(lats) == 0:
            self.fused.setData([], [])
            self.fused_marker.setData([], [])
            return
        xs, ys = lonlat_to_meters_array(lons, lats)
        self.fused.setData(xs, ys)
        self.fused_marker.setData([xs[-1]], [ys[-1]])

    def show_paths(self, raw, fused):
        """Show or hide the raw GPS and fused paths, each with its marker."""
        self.track.setVisible(raw)
        self.marker.setVisible(raw)
        self.fused.setVisible(fused)
        self.fused_marker.setVisible(fused)

    def frame_track(self):
        """Zoom to fit the driven path, with a little margin."""
        if self._track_xy is None:
            return
        xs, ys = self._track_xy
        self.frame_extent(xs.min(), xs.max(), ys.min(), ys.max())

    def frame_extent(self, xmin, xmax, ymin, ymax):
        """Zoom to fit a box in Mercator metres. Triggers a tile load.

        The view is aspect-locked, so the two axes cannot be ranged
        independently - asking for a 1327 m wide lap in a portrait-shaped pane
        and then also asking for its 974 m height leaves one of the two
        requests to be overridden, which silently crops the lap. Instead pick a
        single metres-per-pixel that fits BOTH extents in the pane we actually
        have, and derive each half-span from it.
        """
        cx = (xmax + xmin) / 2.0
        cy = (ymax + ymin) / 2.0
        need_x = (xmax - xmin) * 1.15 + 100.0
        need_y = (ymax - ymin) * 1.15 + 100.0
        w_px = max(1, self.widget.width())
        h_px = max(1, self.widget.height())
        scale = max(need_x / w_px, need_y / h_px)      # metres per pixel
        half_x, half_y = scale * w_px / 2.0, scale * h_px / 2.0
        self.plot.setXRange(cx - half_x, cx + half_x, padding=0)
        self.plot.setYRange(cy - half_y, cy + half_y, padding=0)
        self.update_tiles()
