# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Track Editor: make, correct, verify and upload a venue.

WHY THIS TAB EXISTS. A track in this system is two things: a start/finish line
(a point, a bearing and a width) and a centreline. Both used to be compiled into
the sketch, and the line is the one value in the whole lap engine that fails
SILENTLY when it is wrong. The crossing test only looks for a sign change in
`along`, the distance along the direction of travel:

    along_prev < 0 and along >= 0 and |lateral| < halfWidth and speed > 3 mph

so a bearing more than 90 degrees out inverts the sign, every pass reads + to -,
and the test can never fire. There is no error for that - the car simply never
detects the venue, never starts a lap, and reports track -1 all weekend.

Chuckwalla shipped at 356.5 degrees when cars actually cross the line at 101.6
(measured over 34 crossings in four sessions, circular sd 1.86). Somebody had
entered the bearing the painted line RUNS ALONG instead of the direction of
travel across it - 90 degrees apart - and the result was zero laps timed in
TLM015, TLM016, TLM017 and TLM019. Nothing in the old workflow could have shown
that: there was no way to see the line, no way to measure it against a log, and
changing it meant editing the sketch, regenerating a header and reflashing.

So: ingest any log and see the trace whether a track exists or not; drag the
line, its width and the sector boundaries over the satellite image; build a
centreline out of the laps actually driven; verify against the firmware's own
arithmetic before trusting it; and upload the result over the radio.
"""

import datetime
import math
import os

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets

import centreline_edit as ce
import export_trk
import fetch_track as ft
import filters as flt
import laptiming as lt
import paths
import phone_log
from mapview import (ATTRIBUTION as MAP_ATTRIBUTION, MapView,
                     lonlat_to_meters, lonlat_to_meters_array,
                     meters_to_lonlat)

# The firmware's own floor. The rest of its gates are in
# laptiming.start_line_events: the whole point of the verifier is to answer
# "what will the CAR do", so it has to use the car's rules.
LAP_MIN_SECONDS = lt.MIN_LAP_SECONDS

# CTRK_MAX_POINTS in the sketch: the resident centreline's arrays, which an
# upload now stages into. 5200 covers every venue in gui/tracks at the native
# 1 m spacing (Buttonwillow, the longest, is 4438 points).
#
# It was 1200 while an upload kept its own float buffer in the car's SRAM,
# which meant an uploaded venue was 3.6 m coarse where the same venue copied
# over with a card reader was 1 m - two geometries for one circuit. The car
# writes a .TRK now and reads it back through the same path as any other, so
# there is one.
UPLOAD_MAX_POINTS = 5200
# The firmware keeps a venue name in 20 bytes, one of them the terminator.
CAR_NAME_MAX = 19

# The direction arrow's length on the map, in metres. Long enough to grab and to
# read at track scale; it carries no meaning beyond the bearing.
DIR_HANDLE_M = 60.0

# At most this many centreline handles exist at once. A lap has 27-211 control
# points and an interactive graphics item for each is enough to make panning
# stutter; only the ones in view get a handle. The cap is also the prompt to
# zoom in, which is how a corner gets corrected anyway.
CL_HANDLE_MAX = 80


def metres_per_degree(lat_deg):
    """The firmware's lineGeometry() expansion, to the digit."""
    phi = math.radians(lat_deg)
    return (111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi),
            111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi))


def line_geometry(lat0, lon0, heading_deg, lats, lons):
    """along / lateral for a whole trace, exactly as the firmware computes them.

    `heading_deg` is the compass bearing of TRAVEL ACROSS the line, so its unit
    vector in (East, North) is (sin h, cos h): `along` is distance past the
    line and `lateral` is distance along the line from its marker point.
    """
    m_lat, m_lon = metres_per_degree(lat0)
    e = (np.asarray(lons, float) - lon0) * m_lon
    n = (np.asarray(lats, float) - lat0) * m_lat
    hr = math.radians(heading_deg)
    ne, nn = math.sin(hr), math.cos(hr)
    return e * ne + n * nn, -e * nn + n * ne


def signed_area(x, y):
    """Shoelace in (East, North). Positive = counterclockwise seen from above."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def rotation_sense(x, y):
    return "counterclockwise" if signed_area(x, y) > 0 else "clockwise"


def line_crossing(track, line):
    """Where the start/finish line crosses the centreline.

    Returns (s_metres, lateral, index) of the crossing, or None.

    Found by the sign change of `along` between consecutive centreline
    vertices - the same test the car applies to GPS fixes, run over the
    centreline instead. The crossing is interpolated within the segment, so the
    answer is not quantised to the vertex spacing.

    Only crossings in the DIRECTION OF TRAVEL count (`along` going - to +) and
    only inside the line's half-width, because a circuit can pass the same
    piece of tarmac the other way or well off to one side, and anchoring to
    that would put s = 0 somewhere no lap ever starts.

    Where a track crosses the line more than once - a figure of eight, or a
    line placed across two legs - the one nearest the marker wins, since that
    is the one the user was aiming at.
    """
    along, lateral = line_geometry(line.lat, line.lon, line.heading,
                                   track.lat, track.lon)
    n = len(along)
    s_cl = np.asarray(track.s, float)
    best = None
    for i in range(n):
        j = (i + 1) % n
        a0, a1 = along[i], along[j]
        if not (a0 < 0.0 <= a1):
            continue
        span = a1 - a0
        f = (-a0 / span) if abs(span) > 1e-9 else 0.0
        lat_at = lateral[i] + f * (lateral[j] - lateral[i])
        if abs(lat_at) > line.half_width:
            continue
        # arc length of the crossing, wrapping at the last segment
        s0 = s_cl[i]
        s1 = s_cl[j] if j else track.length
        s_at = s0 + f * (s1 - s0)
        if best is None or abs(lat_at) < abs(best[1]):
            best = (float(s_at % track.length), float(lat_at), i)
    return best


def s0_offset(track, line):
    """How far the centreline's s = 0 is from the start/finish line.

    Measured ALONG the direction of travel, not as a straight-line distance.
    Only the along component matters: the lap is timed where the car crosses the
    line and the distance axis is read at s = 0, so if those disagree by `d`
    metres the predictive delta compares the car at one place against the
    reference at another. Lateral offset does not do that - and it is always
    present, because the marker is a point on the paint while the centreline is
    where cars actually drive, typically a couple of metres to one side.

    Returns (along, lateral) of s = 0 relative to the line, in metres.
    """
    lat0 = float(track.lat[0])
    lon0 = float(track.lon[0])
    along, lateral = line_geometry(line.lat, line.lon, line.heading,
                                   [lat0], [lon0])
    return float(along[0]), float(lateral[0])


def _move_aside(path, suffix=".deleted"):
    """Rename a file to something nothing reads, and return the new path.

    `<file>.deleted`, numbered if that is taken. Both `Track.available()` and
    `paths.list_names()` select on the extension, so a renamed file leaves
    every list in the app at once while staying in the directory the person
    who deleted it will look in. os.replace within one directory is atomic, so
    there is no window in which a venue is half-gone.
    """
    base = path + suffix
    out = base
    n = 2
    while os.path.exists(out):
        out = "%s-%d" % (base, n)
        n += 1
    os.replace(path, out)
    return out


def offset_latlon(lat, lon, east_m, north_m):
    m_lat, m_lon = metres_per_degree(lat)
    return lat + north_m / m_lat, lon + east_m / m_lon


class TrackLine:
    """The four numbers the firmware's TRACKS[] entry holds."""

    def __init__(self, lat=0.0, lon=0.0, heading=0.0, half_width=25.0):
        self.lat = float(lat)
        self.lon = float(lon)
        self.heading = float(heading) % 360.0
        self.half_width = float(half_width)

    def copy(self):
        return TrackLine(self.lat, self.lon, self.heading, self.half_width)


def find_crossings(t, lats, lons, speed_mph, line, dist_m=None, length=None):
    """Every crossing the FIRMWARE would act on, with its interpolated instant.

    The line's geometry, then laptiming.start_line_events for the car's rules.

    Only rows where the position actually CHANGED are stepped, because the car
    runs this once per GPS fix and the log is written at twice the fix rate - a
    row-rate replay would halve the quantisation that interpolation exists to
    remove and so understate it.

    Returns a list of dicts: index, time (interpolated, s), lateral, heading of
    travel there, whether it completes a lap (`armed`), and whether that lap
    could be a best (`record`).
    """
    lats = np.asarray(lats, float)
    lons = np.asarray(lons, float)
    speed_mph = np.nan_to_num(np.asarray(speed_mph, float), nan=0.0)
    along, lateral = line_geometry(line.lat, line.lon, line.heading, lats, lons)

    ok = np.isfinite(lats) & np.isfinite(lons)
    moved = np.ones(len(lats), bool)
    moved[1:] = (lats[1:] != lats[:-1]) | (lons[1:] != lons[:-1])
    idx = np.flatnonzero(ok & moved)
    if len(idx) < 2:
        return []

    t = np.asarray(t, float)
    dist = None if dist_m is None else np.asarray(dist_m, float)[idx]
    events = lt.start_line_events(
        t[idx], along[idx], np.abs(lateral[idx]) < line.half_width,
        speed_mph[idx], dist, None if dist is None else length,
        far=np.hypot(along[idx], lateral[idx]) > lt.ARM_METRES)

    m_lat, m_lon = metres_per_degree(line.lat)
    out = []
    was_clean = False
    for e in events:
        k = int(idx[e["k"]])
        # Heading of travel AT the crossing, over a window wide enough to be a
        # direction rather than one fix of noise.
        a = max(0, k - 20)
        b = min(len(lats) - 1, k + 20)
        de = (lons[b] - lons[a]) * m_lon
        dn = (lats[b] - lats[a]) * m_lat
        out.append({
            "i": k,
            "t": e["t"],
            "t_snapped": float(t[k]),
            "lateral": float(lateral[k]),
            "heading": math.degrees(math.atan2(de, dn)) % 360.0,
            "armed": e["lap"],
            "record": e["lap"] and e["full"] and e["clean"] and was_clean,
            "lat": float(lats[k]),
            "lon": float(lons[k]),
        })
        was_clean = e["clean"]
    return out


def laps_from_crossings(cross):
    """Crossing instants -> lap times, applying the car's LAP_MIN_SECONDS floor.

    The first crossing only identifies the venue; it does not complete a lap.
    """
    laps = []
    for a, b in zip(cross[:-1], cross[1:]):
        if not b["armed"]:
            continue
        dur = b["t"] - a["t"]
        if dur >= LAP_MIN_SECONDS:
            laps.append({"from": a, "to": b, "time": dur,
                         "time_snapped": b["t_snapped"] - a["t_snapped"]})
    return laps


def centreline_from_laps(lats, lons, laps, spacing=1.0, sigma=3.0):
    """Average the driven laps into one closed centreline.

    Averaging rather than picking a lap: every lap cuts different corners, and
    the mean of several is closer to the middle of the road than any one of
    them. Each lap is normalised to its own arc length first, so laps of
    slightly different length still line up corner for corner - which plain
    index averaging would not do.

    The result is then resampled and smoothed by fetch_track's own functions, so
    an edited track is built exactly like a fetched one.
    """
    if not laps:
        return None
    N = 2000
    xs, ys = [], []
    lat0 = float(np.nanmean(lats))
    lon0 = float(np.nanmean(lons))
    m_lat, m_lon = metres_per_degree(lat0)
    for lap in laps:
        a, b = lap["from"]["i"], lap["to"]["i"]
        if b - a < 20:
            continue
        la = lats[a:b + 1]
        lo = lons[a:b + 1]
        good = np.isfinite(la) & np.isfinite(lo)
        if good.sum() < 20:
            continue
        x = (lo[good] - lon0) * m_lon
        y = (la[good] - lat0) * m_lat
        seg = np.hypot(np.diff(x), np.diff(y))
        s = np.concatenate([[0.0], np.cumsum(seg)])
        if s[-1] <= 1.0:
            continue
        u = np.linspace(0.0, s[-1], N, endpoint=False)
        xs.append(np.interp(u, s, x))
        ys.append(np.interp(u, s, y))
    if not xs:
        return None
    return (np.mean(xs, axis=0), np.mean(ys, axis=0), lat0, lon0,
            len(xs), spacing, sigma)


def decimate_for_upload(track, max_points=UPLOAD_MAX_POINTS):
    """Thin a centreline to what fits in the car's SRAM, keeping it closed.

    Resampled by arc length rather than taking every k-th point, so the spacing
    stays uniform - the firmware derives s as index * spacing and a ragged step
    would put that error straight into the distance axis.

    The projection refines along the segment between points, so what the coarser
    spacing leaves behind is the chord-versus-arc sagitta: at 3.6 m in a 20 m
    hairpin that is 8 cm, two orders below the GPS.
    """
    n = min(max_points, len(track.x))
    s_cl = np.append(track.s, track.length)
    x_cl = np.append(track.x, track.x[0])
    y_cl = np.append(track.y, track.y[0])
    u = np.linspace(0.0, track.length, n, endpoint=False)
    return (np.interp(u, s_cl, x_cl), np.interp(u, s_cl, y_cl),
            track.length / n)


def upload_lines(name, track, line, sectors):
    """The TRK command lines that install this track on the car.

    Checksums are computed over exactly the bytes the firmware checks: it strips
    "TRK" and the spaces after it, so the CRC covers the body from "NEW"/"PT"
    onwards. A second CRC accumulated over every PT body is checked at TRK END -
    a per-line CRC cannot notice a line that never arrived, or two that arrived
    out of order, and over 150 lines of radio that is the failure that matters.
    """
    from estimator_tab import crc16

    # The venue's OWN points when they fit, quantised by export_trk's own
    # rounding - not a resample. A venue that fits must go up unchanged, or
    # the file the car writes is a different venue from the file the exporter
    # writes and the two can never be compared again.
    if len(track.x) <= UPLOAD_MAX_POINTS:
        x, y = np.asarray(track.x, float), np.asarray(track.y, float)
        spacing = track.length / len(x)
    else:
        x, y, spacing = decimate_for_upload(track)
    n = len(x)
    # Decimetres, as integers, exactly as export_trk writes them into the
    # file. The wire used to carry "%.2f" metres and the car rounded that to
    # decimetres, which is two roundings of one number: measured over all
    # eight venues, 51 to 769 points a venue came out one decimetre from the
    # exporter's answer, and the CRC with them.
    xi = export_trk._round_half_up(x * 10.0)
    yi = export_trk._round_half_up(y * 10.0)
    # ONE derivation of the search window, export_trk's, because the car and
    # that exporter both write this file format and the same venue has to come
    # out the same either way. This used to compute its own - round() against
    # the exporter's floor, a floor of 2 against its 4, and the resampled
    # spacing against the declared one - so an uploaded venue and a copied one
    # could carry different windows and project differently.
    #
    # Clamped only to the firmware's own rule: the window has to stay
    # comfortably inside half the track's closest self-approach, or a noisy
    # fix snaps onto the wrong leg where the circuit doubles back and s jumps
    # by hundreds of metres.
    half = max(2, min(n // 2 - 1, export_trk.half_window(track)[0]))

    # SPACING at six decimals, the exporter's precision, not four. The car
    # derives s as index * spacing over thousands of points, so the two files
    # have to declare the same number to the same digit.
    # EXACTLY the precision export_trk.py writes into the file: the car keeps
    # these fields as text and writes them back verbatim rather than
    # re-formatting them, so %.8f here would put eight decimals in a LINE
    # record the exporter writes with seven. The heading is reduced here for
    # the same reason - the file carries it mod 360.
    bodies = ["NEW %s %.8f %.8f %.6f %d %.2f %d %.7f %.7f %.3f %.1f"
              % (name, track.lat0, track.lon0, spacing, n, track.length, half,
                 line.lat, line.lon, line.heading % 360.0, line.half_width)]
    pts = []
    # Eight pairs a line. In decimetres the worst case is 16 fields of 6
    # characters plus "PT 4296 " and "*XXXX", which is 109 of the car's
    # 200-byte command buffer - fewer, longer lines matter on a link that
    # manages 2.4 kB/s.
    for i in range(0, n, 8):
        chunk = " ".join("%d %d" % (xi[j], yi[j])
                         for j in range(i, min(i + 8, n)))
        pts.append("PT %d %s" % (i, chunk))
    crc = 0xFFFF
    for b in pts:
        crc = crc16(b.encode("ascii"), crc)
    bodies += pts
    # The sectors ride on END rather than arriving as a SEC command after it.
    # The car writes /TRACKS/<name>.TRK at END, so a boundary sent afterwards
    # would sit in the car's live globals and not in the file - and the file is
    # the only thing either side reads at the next boot.
    end = "END %04X" % crc
    if len(sectors) >= 2:
        end += " %.2f %.2f" % (sectors[0], sectors[1])
    bodies.append(end)
    out = ["TRK " + b + "*%04X" % crc16(b.encode("ascii")) for b in bodies]
    return out, n, spacing, half


class TrackEditor(QtWidgets.QWidget):
    """Ingest a log, see it on the map, edit the track, verify it, upload it."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.estimator = None          # set by AnalysisWindow; owns the port
        # Called when the track LIST changes - created, renamed or deleted.
        # Set by whoever assembles the tabs, like `estimator` above it.
        self.tracks_changed = None

        self.path = None
        self.t = None
        self.lat = None
        self.lon = None
        self.speed = None
        self.track = None              # lt.Track or None
        self.line = TrackLine()
        self.sectors = [0.0, 0.0]      # metres into the lap, 0 = unset
        self.cross = []
        self.laps = []
        self._updating = False
        self._framed = False

        # ---- centreline editing (see gui/centreline_edit.py) ----
        self.cl_on = False             # edit mode?
        self.cl_px = None              # control points, in the TRACK's frame
        self.cl_py = None
        self.cl_tx = None              # tangents; NaN = follow the neighbours
        self.cl_ty = None
        self.cl_base = None            # the geometry edit mode started from
        self.cl_shown = []             # which control point each handle shows
        self.cl_dev = (float("nan"), float("nan"))
        self.cl_len = float("nan")
        # Tracing a venue from nothing: clicked points as (lat, lon), in the
        # order the cars go. None when not drawing.
        self.cl_draw = None

        root = QtWidgets.QVBoxLayout(self)

        bar = QtWidgets.QHBoxLayout()
        b_open = QtWidgets.QPushButton("Open log...")
        b_open.clicked.connect(self.open_log)
        b_open.setToolTip("Any telemetry CSV. The trace is drawn whether or "
                          "not a track is selected.")
        bar.addWidget(b_open)

        bar.addWidget(QtWidgets.QLabel("Track"))
        self.track_combo = QtWidgets.QComboBox()
        self.track_combo.setMinimumWidth(170)
        self._fill_tracks()
        self.track_combo.currentIndexChanged.connect(self._track_changed)
        bar.addWidget(self.track_combo)

        b_seed = QtWidgets.QPushButton("Seed line from log")
        b_seed.setToolTip(
            "Put the start/finish line where the trace crosses the current "
            "line's neighbourhood, with the bearing the car actually drove - "
            "which is the definition of headingDeg, and the thing that was 97 "
            "degrees wrong at Chuckwalla.")
        b_seed.clicked.connect(self.seed_from_log)
        bar.addWidget(b_seed)

        b_laps = QtWidgets.QPushButton("Find laps")
        b_laps.setToolTip("Run the firmware's own crossing test over this log.")
        b_laps.clicked.connect(self.find_laps)
        bar.addWidget(b_laps)

        b_osm = QtWidgets.QPushButton("Centreline from map")
        b_osm.setToolTip(
            "Fetch the centreline from OpenStreetMap - the middle of the "
            "tarmac.\n\n"
            "PREFER THIS over \"from laps\" wherever the circuit is "
            "mapped. Averaging driven laps gives the mean RACING line, "
            "which cuts every corner, so the distance axis ends up biased "
            "by metres in exactly the places a driver is studying.\n\n"
            "Needs internet. Centred on the loaded log's trace, or on the "
            "start/finish line if no log is open.")
        b_osm.clicked.connect(self.centreline_from_map)
        bar.addWidget(b_osm)

        b_build = QtWidgets.QPushButton("Build centreline from laps")
        b_build.setToolTip(
            "Average the driven laps into a centreline, anchored so s = 0 "
            "sits where the line crosses it.\n\n"
            "This is the mean RACING line, not the centre of the track: "
            "it cuts the corners the way the car did. Use it for a venue "
            "with no map - otherwise \"Centreline from map\" gives the "
            "better axis.")
        b_build.clicked.connect(self.build_centreline)
        bar.addWidget(b_build)

        self.b_draw = QtWidgets.QPushButton("Draw centreline")
        self.b_draw.setCheckable(True)
        self.b_draw.setToolTip(
            "Trace a centreline over the imagery, for a venue that is "
            "neither mapped in OpenStreetMap nor ever driven.\n\n"
            "\"Centreline from map\" needs the circuit mapped; \"from "
            "laps\" needs a log that drove it. A new circuit before its first "
            "test day has neither.\n\n"
            "Shift+click around the loop IN THE DIRECTION CARS GO - the "
            "points carry the direction and nothing downstream can recover "
            "it. Ctrl+click removes the nearest point. Four points is enough "
            "to close a loop; a dozen or two gives a usable circuit, and you "
            "can refine it afterwards with \"Edit centreline\".\n\n"
            "Give the venue its name in the Name box first.")
        self.b_draw.toggled.connect(self._cl_draw_toggle)
        bar.addWidget(self.b_draw)

        self.b_cl = QtWidgets.QPushButton("Edit centreline")
        self.b_cl.setCheckable(True)
        self.b_cl.setToolTip(
            "Correct the centreline by hand, where the map has it wrong.\n\n"
            "Not by dragging the 1 m points - there are thousands of them, and "
            "moving them one at a time leaves kinks the projection reads as "
            "curvature spikes. A sparse set of CONTROL POINTS is derived from "
            "the curve you already have, you drag those, and the 1 m points "
            "are regenerated from the smooth curve through them when you "
            "apply.\n\n"
            "Turning this on does not change the geometry: the control points "
            "are chosen until the curve through them reproduces the original "
            "to within a quarter of a metre, and the panel shows the figure.\n"
            "\n"
            "Zoom into the corner you want to fix - handles appear for the "
            "control points in view.")
        self.b_cl.toggled.connect(self._cl_toggle)
        bar.addWidget(self.b_cl)

        b_verify = QtWidgets.QPushButton("Verify against log")
        b_verify.setToolTip(
            "Would the CAR time laps with this track?\n\n"
            "Runs the firmware's own crossing test - the same geometry, "
            "the same half-width and 3 mph gates, the same arming latch - "
            "over the loaded log, and reports how many laps it would "
            "produce.\n\n"
            "Needs: a start/finish line, and a log that drove past it. A "
            "centreline is optional for timing.\n\n"
            "Every problem it finds comes with the fix for it. This is "
            "the check that would have caught Chuckwalla's start/finish "
            "bearing being 97 degrees out - which timed zero laps across "
            "four sessions and reported nothing wrong.")
        b_verify.clicked.connect(self.verify)
        bar.addWidget(b_verify)

        b_save = QtWidgets.QPushButton("Save track")
        b_save.setToolTip(
            "Write this track everywhere it belongs: its own json file in "
            "gui/tracks/, and then the car's card file in gui/tracks/sd.\n\n"
            "THE JSON IS THE MASTER. Lap Analysis, the Live tab, the car "
            "upload and the .TRK exporter all read the line, the sectors "
            "and the centreline from it, so a correction saved here is a "
            "correction everywhere, and it is still there next time the "
            "track is loaded.\n\n"
            "THE CARD FILE is that same venue in the form the car reads off "
            "its SD card - centreline, start/finish line, sectors and "
            "projection window in one text file - written FROM the json it "
            "has just saved, so the two cannot disagree. Copy it into "
            "/TRACKS on the card. The car reads every *.TRK header at boot "
            "and the "
            "centreline itself when it arrives at that venue, so a card can "
            "hold a whole season while the car holds one venue at a time, "
            "and this is the only way to give it a venue it has never "
            "carried - \"Upload to car\" sends a centreline over the radio "
            "but the car keeps just one of those.\n\n"
            "The report pane names both files and reads the card file back "
            "to check it. Upload the venue to put this line on the car - "
            "there is no compiled table any more, so that part is not "
            "automatic.")
        b_save.clicked.connect(self.save_track)
        bar.addWidget(b_save)

        b_del = QtWidgets.QPushButton("Delete track...")
        b_del.setToolTip(
            "Take this venue out of gui/tracks/, so it stops appearing in "
            "every track list in the app.\n\n"
            "For a centreline that came out wrong: traced in the wrong "
            "place, fetched for the wrong junction, or a duplicate of one "
            "already there. Until now the only way to be rid of one was to "
            "delete the file from a shell, with the app still holding it.\n\n"
            "RECOVERABLE. The json is RENAMED to <name>.json.deleted beside "
            "itself, never unlinked, and the report pane prints the path - "
            "rename it back and the venue returns. The card file in "
            "gui/tracks/sd goes with it, the same way.\n\n"
            "Reference laps for the venue are never touched, only listed. "
            "And nothing is sent to the car: its copy in /TRACKS stays until "
            "you remove it there - \"TRK CLEAR <name>\" over the radio, or "
            "with the card in a reader.")
        b_del.clicked.connect(self.delete_track)
        bar.addWidget(b_del)

        b_tiles = QtWidgets.QPushButton("Save map tiles...")
        b_tiles.setToolTip(
            "Download the satellite imagery for this venue so the map works "
            "at the track, with no internet.\n\n"
            "THE CURRENT VIEW IS THE PLAN. Zoom and pan so the WHOLE track "
            "is on screen before pressing this: the view at its current zoom "
            "becomes the overview layer, and anything off the edge of it has "
            "no overview tile. It offers to fit the view for you if the "
            "track is hanging off.\n\n"
            "Full detail goes only where it is worth having - the tiles the "
            "centreline runs through, and the ones inside the loop it makes "
            "- at every zoom from the current one up to the deepest the "
            "imagery service actually has here (asked, not assumed). The "
            "rest of the view is saved once, at the current zoom.\n\n"
            "It tells you the tile count and the megabytes BEFORE "
            "downloading anything, and tiles already cached are skipped.")
        b_tiles.clicked.connect(self.save_tiles)
        bar.addWidget(b_tiles)


        b_up = QtWidgets.QPushButton("Upload to car")
        b_up.setToolTip("Send the line, the sectors and the centreline over "
                        "the Estimator Setup tab's connection.")
        b_up.clicked.connect(self.upload)
        bar.addWidget(b_up)
        bar.addStretch(1)
        root.addLayout(bar)

        self.file_label = QtWidgets.QLabel("no log loaded")
        self.file_label.setStyleSheet("color:#909090;")
        root.addWidget(self.file_label)

        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)

        # ---- the map, and everything drawn on it ----
        self.map = MapView()
        self.plot = self.map.plot
        self.trace_item = self.plot.plot([], [], pen=pg.mkPen("#00E5FF", width=1))
        self.centre_item = self.plot.plot([], [], pen=pg.mkPen("#FFFFFF", width=2))
        self.sf_item = self.plot.plot([], [], pen=pg.mkPen("#FF3B30", width=4))
        self.dir_item = self.plot.plot([], [], pen=pg.mkPen("#FF3B30", width=2,
                                                            style=QtCore.Qt.DashLine))
        self.sec_items = [
            self.plot.plot([], [], pen=pg.mkPen("#FFD60A", width=3))
            for _ in range(2)]
        self.cross_item = self.plot.plot(
            [], [], pen=None, symbol="o", symbolSize=7,
            symbolBrush=(255, 214, 10, 180), symbolPen="k")
        self.arrow = pg.ArrowItem(angle=0, headLen=18, tipAngle=30,
                                  brush="#FF3B30", pen=None)
        self.plot.addItem(self.arrow)
        self.labels = []

        # The edited curve, over the white one it would replace, so the change
        # is visible as a change rather than as a new line with no reference.
        self.cl_item = self.plot.plot([], [], pen=pg.mkPen("#34C759", width=2))
        # Every control point, not just the ones with a handle: it is the only
        # way to see, zoomed out, where the curve can be grabbed at all.
        self.cl_dots = self.plot.plot(
            [], [], pen=None, symbol="o", symbolSize=5,
            symbolBrush=(52, 199, 89, 160), symbolPen=None)
        self.cl_tan_item = self.plot.plot(
            [], [], pen=pg.mkPen("#34C759", width=1,
                                 style=QtCore.Qt.DotLine), connect="finite")
        for it in (self.cl_item, self.cl_dots, self.cl_tan_item):
            it.setVisible(False)
        self.cl_handles = []           # pooled position handles
        self.cl_tan_handles = []       # pooled tangent handles
        # Being traced: the clicks, and the closed curve they imply.
        self.draw_item = self.plot.plot(
            [], [], pen=pg.mkPen("#FF9500", width=1,
                                 style=QtCore.Qt.DashLine))
        self.draw_dots = self.plot.plot(
            [], [], pen=None, symbol="o", symbolSize=8,
            symbolBrush=(255, 149, 0, 200), symbolPen="k")
        self.draw_curve = self.plot.plot([], [],
                                         pen=pg.mkPen("#FF9500", width=2))
        for it in (self.draw_item, self.draw_dots, self.draw_curve):
            it.setVisible(False)

        # Draggable handles. TargetItem emits while it is dragged, so the
        # drawing follows the mouse rather than jumping at release.
        self.h_sf = pg.TargetItem(movable=True, size=14, symbol="o",
                                  brush="#FF3B30", pen=pg.mkPen("w", width=1))
        self.h_dir = pg.TargetItem(movable=True, size=12, symbol="t",
                                   brush="#FF9500", pen=pg.mkPen("w", width=1))
        self.h_wid = pg.TargetItem(movable=True, size=11, symbol="s",
                                   brush="#5AC8FA", pen=pg.mkPen("w", width=1))
        self.h_sec = [
            pg.TargetItem(movable=True, size=11, symbol="d",
                          brush="#FFD60A", pen=pg.mkPen("k", width=1))
            for _ in range(2)]
        for h in (self.h_sf, self.h_dir, self.h_wid, *self.h_sec):
            self.plot.addItem(h)
        self.h_sf.sigPositionChanged.connect(lambda *_: self._drag("sf"))
        self.h_dir.sigPositionChanged.connect(lambda *_: self._drag("dir"))
        self.h_wid.sigPositionChanged.connect(lambda *_: self._drag("wid"))
        self.h_sec[0].sigPositionChanged.connect(lambda *_: self._drag("s0"))
        self.h_sec[1].sigPositionChanged.connect(lambda *_: self._drag("s1"))
        # s = 0 follows the line, but only once the mouse is RELEASED. The
        # roll is lossless so doing it mid-drag would be harmless, but it
        # redraws the whole centreline and there is no reason to do that forty
        # times a second. Width too: the half-width decides which crossing is
        # inside the gate at all.
        for h in (self.h_sf, self.h_dir, self.h_wid):
            h.sigPositionChangeFinished.connect(lambda *_: self._auto_anchor())

        # Centreline handles exist only for the control points in view, so the
        # set has to be rebuilt on pan and zoom - debounced, like the tiles.
        self._cl_timer = QtCore.QTimer(self)
        self._cl_timer.setSingleShot(True)
        self._cl_timer.setInterval(140)
        self._cl_timer.timeout.connect(self._cl_sync_handles)
        self.plot.sigRangeChanged.connect(
            lambda *_: self._cl_timer.start() if self.cl_on else None)
        self.plot.scene().sigMouseClicked.connect(self._cl_click)
        split.addWidget(self.map)

        # ---- the numbers, which the drags and the boxes both write ----
        side = QtWidgets.QWidget()
        sv = QtWidgets.QVBoxLayout(side)
        form = QtWidgets.QFormLayout()
        self.name_edit = QtWidgets.QLineEdit("new_track")
        form.addRow("Name", self.name_edit)
        self.lat_edit = QtWidgets.QDoubleSpinBox()
        self.lat_edit.setDecimals(7)
        self.lat_edit.setRange(-90.0, 90.0)
        self.lon_edit = QtWidgets.QDoubleSpinBox()
        self.lon_edit.setDecimals(7)
        self.lon_edit.setRange(-180.0, 180.0)
        self.hdg_edit = QtWidgets.QDoubleSpinBox()
        self.hdg_edit.setDecimals(2)
        self.hdg_edit.setRange(0.0, 359.99)
        self.hdg_edit.setWrapping(True)
        self.hdg_edit.setSuffix(" deg")
        self.wid_edit = QtWidgets.QDoubleSpinBox()
        self.wid_edit.setRange(2.0, 200.0)
        self.wid_edit.setValue(25.0)
        self.wid_edit.setSuffix(" m")
        form.addRow("S/F latitude", self.lat_edit)
        form.addRow("S/F longitude", self.lon_edit)
        form.addRow("Travel bearing", self.hdg_edit)
        form.addRow("Half-width", self.wid_edit)
        self.sec_edit = []
        for i in range(2):
            sb = QtWidgets.QDoubleSpinBox()
            sb.setRange(0.0, 20000.0)
            sb.setDecimals(1)
            sb.setSuffix(" m")
            self.sec_edit.append(sb)
            form.addRow("Sector %d at" % (i + 1), sb)
        sv.addLayout(form)
        for w in (self.lat_edit, self.lon_edit, self.hdg_edit, self.wid_edit,
                  *self.sec_edit):
            w.valueChanged.connect(self._fields_changed)

        # ---- the centreline edit panel, hidden until it is switched on ----
        self.cl_box = QtWidgets.QGroupBox("Centreline")
        clv = QtWidgets.QVBoxLayout(self.cl_box)
        clv.setSpacing(4)
        clf = QtWidgets.QFormLayout()
        self.cl_tol = QtWidgets.QDoubleSpinBox()
        self.cl_tol.setRange(0.05, 2.0)
        self.cl_tol.setSingleStep(0.05)
        self.cl_tol.setDecimals(2)
        self.cl_tol.setValue(0.25)
        self.cl_tol.setSuffix(" m")
        self.cl_tol.setToolTip(
            "How closely the control points must reproduce the curve you "
            "already have.\n\n"
            "Tighter means more handles. 0.25 m - a quarter of the point "
            "spacing, inside the half-metre the projection already rounds "
            "to - gives 27 handles on the testbed and about 200 on a 4 km "
            "circuit.\n\n"
            "Changing this re-derives the control points and DISCARDS any "
            "dragging done so far.")
        # Re-deriving throws away the dragging, so it waits for the value to
        # be COMMITTED rather than firing on every keystroke.
        self.cl_tol.editingFinished.connect(
            lambda: self._cl_derive() if self.cl_on else None)
        clf.addRow("Fit to within", self.cl_tol)
        clv.addLayout(clf)
        self.cl_tan_show = QtWidgets.QCheckBox("Tangent handles")
        self.cl_tan_show.setToolTip(
            "Show each control point's tangent as a second handle.\n\n"
            "Drag it to set which way the curve leaves the point and how hard "
            "it pulls - that is how a corner is made to turn in earlier "
            "without moving where it apexes. Ctrl+click a tangent handle to "
            "hand it back to the automatic estimate.\n\n"
            "Dragging a POINT carries its tangent with it, so the curve moves "
            "one metre per metre of drag and nothing else changes. Turning "
            "the curve is this handle's job, not the point's.")
        self.cl_tan_show.toggled.connect(lambda *_: self._cl_sync_handles())
        clv.addWidget(self.cl_tan_show)
        self.cl_help = QtWidgets.QLabel(
            "Drag a handle to move the curve.\n"
            "Shift+click the curve to add a handle.\n"
            "Ctrl+click a handle to remove it.")
        self.cl_help.setStyleSheet("color:#808080;")
        clv.addWidget(self.cl_help)
        self.cl_status = QtWidgets.QLabel("")
        self.cl_status.setWordWrap(True)
        self.cl_status.setStyleSheet("color:#80c080;")
        clv.addWidget(self.cl_status)
        clr = QtWidgets.QHBoxLayout()
        clr.setSpacing(4)
        b_cl_apply = QtWidgets.QPushButton("Apply to 1 m points")
        b_cl_apply.setToolTip(
            "Regenerate the centreline from the edited curve: resample it to "
            "uniform 1 m spacing by arc length, recompute s, and re-anchor "
            "s = 0 to the start/finish crossing.\n\n"
            "Through the same resampler that built every track here, so the "
            "result is the same kind of object as a fetched one.\n\n"
            "Not saved to disk until \"Save track\".")
        b_cl_apply.clicked.connect(self.cl_apply)
        clr.addWidget(b_cl_apply)
        b_cl_revert = QtWidgets.QPushButton("Revert")
        b_cl_revert.setToolTip("Throw away the edit and start from the "
                               "geometry this track had when edit mode was "
                               "switched on.")
        b_cl_revert.clicked.connect(self.cl_revert)
        clr.addWidget(b_cl_revert)
        clv.addLayout(clr)
        self.cl_box.setVisible(False)
        sv.addWidget(self.cl_box)

        # ---- tracing a venue from nothing ----
        self.draw_box = QtWidgets.QGroupBox("Draw centreline")
        dv = QtWidgets.QVBoxLayout(self.draw_box)
        dv.setSpacing(4)
        self.draw_help = QtWidgets.QLabel(
            "Shift+click round the loop, in the\n"
            "direction the cars go.\n"
            "Ctrl+click removes the nearest point.")
        self.draw_help.setStyleSheet("color:#808080;")
        dv.addWidget(self.draw_help)
        self.draw_status = QtWidgets.QLabel("")
        self.draw_status.setWordWrap(True)
        self.draw_status.setStyleSheet("color:#c09050;")
        dv.addWidget(self.draw_status)
        dr = QtWidgets.QHBoxLayout()
        dr.setSpacing(4)
        b_draw_rev = QtWidgets.QPushButton("Reverse")
        b_draw_rev.setToolTip(
            "Flip the direction of travel.\n\n"
            "Worth getting right here: a venue's own card file has no reverse "
            "flag - the order of its points IS its direction - so a loop drawn "
            "backwards times laps perfectly and runs distance the wrong way "
            "round the circuit.")
        b_draw_rev.clicked.connect(self.cl_draw_reverse)
        dr.addWidget(b_draw_rev)
        b_draw_done = QtWidgets.QPushButton("Finish")
        b_draw_done.setToolTip(
            "Turn the traced loop into a centreline: the spline through your "
            "points, resampled to uniform 1 m by arc length.\n\n"
            "Then place the start/finish line on it - s = 0 re-anchors "
            "itself to wherever the line crosses - and \"Verify against "
            "log\" once you have a lap. Nothing is written until \"Save "
            "track\".")
        b_draw_done.clicked.connect(self.cl_draw_finish)
        dr.addWidget(b_draw_done)
        dv.addLayout(dr)
        self.draw_box.setVisible(False)
        sv.addWidget(self.draw_box)

        self.sense_label = QtWidgets.QLabel("")
        self.sense_label.setWordWrap(True)
        self.sense_label.setStyleSheet("color:#80a0c0;")
        sv.addWidget(self.sense_label)

        sv.addWidget(QtWidgets.QLabel("Report"))
        self.report = QtWidgets.QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setFont(QtGui.QFont("Consolas", 8))
        sv.addWidget(self.report, 1)
        side.setMinimumWidth(300)
        split.addWidget(side)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        root.addWidget(split, 1)

        self._sync_fields()

    # ------------------------------------------------------------------ setup
    def _fill_tracks(self):
        self.track_combo.blockSignals(True)
        self.track_combo.clear()
        self.track_combo.addItem("(no track - trace only)", None)
        for name in lt.Track.available():
            self.track_combo.addItem(name, name)
        self.track_combo.blockSignals(False)

    def _log(self, text):
        self.report.appendPlainText(text)

    def _say(self, text, ms=8000):
        w = self.window()
        if hasattr(w, "statusBar"):
            w.statusBar().showMessage(text, ms)

    # ------------------------------------------------------------- log import
    def open_log(self):
        from telemetry_gui import load_log

        start = os.path.join(paths.bundle_dir(), "sample_logs")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open telemetry log", start if os.path.isdir(start) else "",
            "Telemetry CSV (*.csv *.CSV);;All files (*)")
        if not path:
            return
        phone = phone_log.is_phone_log(path)
        # Four channels, not forty: the row dicts for a 33 MB log are
        # hundreds of megabytes and this tab wants a trace, not a table.
        got = load_log(self, path, fields=("uptime", "latitude", "longitude",
                                           "speedMph"),
                       reader=phone_log.read_phone_log if phone else None)
        if got is None:
            self._say("cancelled - %s not loaded" % os.path.basename(path))
            return
        if phone:
            t, la, lo, sp = got.positions()
        else:
            t = got["uptime"]
            la, lo, sp = got["latitude"], got["longitude"], got["speedMph"]
        if not len(t):
            QtWidgets.QMessageBox.warning(
                self, "Nothing to read",
                "No usable GPS fixes in that phone log." if phone else
                "No valid '$' telemetry records in that file.")
            return
        self.path = path
        self.t = np.array(t, float)
        la = np.array(la, float)
        lo = np.array(lo, float)
        # The receiver's no-fix sentinel is (24.0, 121.0), not (0, 0) - a real
        # place off Taiwan, which a "!= 0" test happily accepts and then draws
        # a line to from California.
        bad = (((np.abs(la - 24.0) < 0.01) & (np.abs(lo - 121.0) < 0.01))
               | (la == 0.0) | (lo == 0.0))
        la[bad] = np.nan
        lo[bad] = np.nan
        # The SAME conditioning Lap Analysis applies, for the same reason and
        # from the same module: rejection only, no smoothing (FilterSettings
        # leaves the low-pass off, and lat/lon are excluded from it even when
        # it is on, because smoothing a position moves the lap time).
        #
        # Without it one spliced NMEA sentence is enough to invent a crossing.
        # TLM004 has exactly one, at t = 150.68 - speed 44800 mph, the line
        # geometry reading 8.9 million metres - and because `along` went hugely
        # negative and back, it looked like a pass over the line. The editor
        # timed its first lap from that phantom (1:21.12) while Lap Analysis,
        # which filters, said 1:29.11.
        clean, rep = flt.apply_filters(
            {"latitude": la, "longitude": lo, "speedMph": np.array(sp, float)},
            flt.FilterSettings())
        la, lo = clean["latitude"], clean["longitude"]
        self.lat, self.lon = la, lo
        self.speed = clean["speedMph"]
        self.cross = []
        self.laps = []
        self._framed = False

        fixes = int(np.sum(np.isfinite(la)))
        dur = self.t[-1] - self.t[0] if len(self.t) > 1 else 0.0
        self.file_label.setText(
            "%s - %d records, %.0f s, %d usable fixes (%d rejected as no-fix)"
            % (os.path.basename(path), len(self.t), dur, fixes, int(bad.sum())))
        self.report.clear()
        self._log("loaded %s" % os.path.basename(path))
        if phone:
            self._log("  phone log: %d of %d GPS fixes usable, %s"
                      % (got.used, got.fixes,
                         "path by the phone's filter" if len(got.kinds["F"])
                         else "the path between them filled in"))
        for k, v in sorted(rep.items(), key=lambda kv: -kv[1]):
            self._log("  filtered - %s: %d samples" % (k, v))
        if fixes:
            self._log("  trace spans %.6f..%.6f lat, %.6f..%.6f lon"
                      % (np.nanmin(la), np.nanmax(la),
                         np.nanmin(lo), np.nanmax(lo)))
            # The question the user asked of chuckwalla_rev, answered for
            # whatever was just loaded, from the trace rather than from a map
            # read by eye.
            m = np.isfinite(la) & np.isfinite(lo) & (self.speed > 5.0)
            if m.sum() > 100:
                m_lat, m_lon = metres_per_degree(float(np.nanmean(la)))
                a = signed_area((lo[m] - np.nanmean(lo)) * m_lon,
                                (la[m] - np.nanmean(la)) * m_lat)
                self._log("  driven loop runs %s seen from above"
                          % ("counterclockwise" if a > 0 else "clockwise"))
        else:
            self._log("  no usable GPS fixes - nothing to draw")
        if self.track is None and fixes:
            self._auto_pick_track()
        self._redraw()

    def _auto_pick_track(self):
        """Adopt a local centreline if the trace actually sits on one.

        Measured, not guessed: the median |lateral| of the fixes against each
        candidate has to come in under the firmware's own 25 m half-width.

        Geometry alone cannot finish the job, because a venue and its reverse
        are the SAME curve - testbed and testbed_rev score 2.51 m against each
        other to the centimetre on TLM002. The direction is in the data, not in
        the shape: whichever one `s` runs forward along is the one being driven
        (+3184 m of net progress against -3184 m), and picking the other gives
        a trace that looks perfect on the map and times no laps at all.
        """
        la, lo = self.lat, self.lon
        good = np.isfinite(la) & np.isfinite(lo)
        if good.sum() < 50:
            return
        step = max(1, int(good.sum() // 400))
        sel = np.flatnonzero(good)[::step]
        cands = []
        for name in lt.Track.available():
            try:
                trk = lt.Track.load(name)
            except Exception:
                continue
            x, y = trk.enu(la[sel], lo[sel])
            d = np.min(np.hypot(x[:, None] - trk.x[None, ::7],
                                y[:, None] - trk.y[None, ::7]), axis=1)
            med = float(np.median(d))
            if med < 25.0:
                cands.append((med, name, trk))
        if not cands:
            return
        cands.sort(key=lambda c: c[0])
        best, best_med = cands[0][1], cands[0][0]
        tie = [c for c in cands if c[0] < best_med + 1.0]
        if len(tie) > 1:
            scored = []
            for med, name, trk in tie:
                x, y = trk.enu(la, lo)
                s, _lat, _ok = lt.project(trk, x, y)
                ds = np.diff(s)
                ds = ds[np.isfinite(ds)]
                ds = ds[np.abs(ds) < trk.length / 4.0]   # drop the seam wrap
                scored.append((float(np.sum(ds)), name, med))
            scored.sort(reverse=True)
            best, best_med = scored[0][1], scored[0][2]
            self._log("  %s fit the trace equally (within 1 m); %r is the one "
                      "it was driven in (%+.0f m of progress against %+.0f)"
                      % (", ".join(n for _v, n, _m in scored), best,
                         scored[0][0], scored[-1][0]))
        i = self.track_combo.findData(best)
        if i >= 0:
            self.track_combo.setCurrentIndex(i)          # fires _track_changed
            self._log("  auto-picked track %r (median %.1f m off its "
                      "centreline)" % (best, best_med))

    # ------------------------------------------------------------ track model
    def _cl_stop(self):
        """Leave centreline editing, discarding any drag in progress.

        Called when the venue changes. Control points are positions in ONE
        curve's frame; carrying them across a track change would apply one
        venue's corrections to another's geometry, in a frame with a different
        origin, and the result would look entirely plausible on the map.
        """
        if self.cl_on:
            self.b_cl.setChecked(False)      # toggled -> _cl_toggle(False)
        if self.cl_draw is not None:
            self.b_draw.setChecked(False)

    def _track_changed(self):
        self._cl_stop()
        name = self.track_combo.currentData()
        self.track = None
        self.sectors = [0.0, 0.0]
        if name:
            try:
                self.track = lt.Track.load(name)
            except Exception as exc:
                QtWidgets.QMessageBox.warning(self, "Track",
                                              "Could not load: %s" % exc)
            else:
                self.name_edit.setText(name)
                L = self.track.length
                self._log("track %s: %d points, %.1f m, %s from above, "
                          "self-approach %.1f m"
                          % (name, len(self.track.x), L,
                             rotation_sense(self.track.x, self.track.y),
                             self.track.min_self_approach()))

                # THE FILE WINS. Anything saved here is what the user put
                # there, and re-deriving it would throw their edit away - which
                # is exactly what this used to do on every selection.
                sf = self.track.start_finish
                if sf:
                    self.line = TrackLine(sf["lat"], sf["lon"],
                                          sf["heading_deg"],
                                          sf["half_width_m"])
                    self._log("  start/finish from the file: %.7f, %.7f at "
                              "%.2f deg, half-width %.1f m"
                              % (self.line.lat, self.line.lon,
                                 self.line.heading, self.line.half_width))
                else:
                    # Nothing saved yet, so make a starting guess: s = 0 is the
                    # start/finish by construction, and the centreline's own
                    # tangent there is the best available estimate of the
                    # direction of travel. It is only an estimate - 24.7 deg
                    # from what cars drive at the testbed - so say so.
                    self.line = TrackLine(float(self.track.lat[0]),
                                          float(self.track.lon[0]),
                                          self._centreline_tangent(), 25.0)
                    self._log("  no start/finish saved in this file - seeded "
                              "from the centreline tangent at s=0 (%.2f deg)."
                              % self.line.heading)
                    self._log("  MEASURE IT: open a log and press \"Seed line "
                              "from log\", then \"Save track\".")

                saved_sec = self.track.sector_bounds()
                if saved_sec:
                    self.sectors = [round(v, 1) for v in saved_sec[:2]]
                    while len(self.sectors) < 2:
                        self.sectors.append(0.0)
                    self._log("  sectors from the file: %s"
                              % ", ".join("%.1f m (%.1f%%)"
                                          % (v, 100.0 * v / L)
                                          for v in self.sectors if v > 0))
                else:
                    self.sectors = [round(L / 3.0, 1), round(2.0 * L / 3.0, 1)]
                    self._log("  no sectors saved - defaulted to thirds")
        self._framed = False
        self.cross = []
        self.laps = []
        self._sync_fields()
        self._redraw()

    def _centreline_tangent(self, half_m=15.0):
        """Bearing of travel at s = 0, from a CENTRED window.

        Centred, not forward: a forward difference reads the outgoing tangent
        one way round and the incoming one the other, and where the line sits on
        a curve those differ - 10 degrees at Chuckwalla. Centred, a track and
        its reverse come out exactly 180 apart, which is the property the
        firmware's two entries have to satisfy.
        """
        trk = self.track
        if trk is None:
            return self.line.heading
        n = len(trk.x)
        k = max(1, int(round(half_m / trk.spacing)))
        a, b = (-k) % n, k % n
        return math.degrees(math.atan2(trk.x[b] - trk.x[a],
                                       trk.y[b] - trk.y[a])) % 360.0

    # ------------------------------------------------------------ seeding
    def seed_from_log(self):
        """Measure the line from the trace instead of typing it.

        The bearing is a circular mean over every pass, because one pass is one
        sample of a quantity with a few degrees of spread and the mean of a dozen
        is what belongs in the table. Passes on a different leg that happen to
        come close are dropped by consistency with the majority direction, which
        is what the testbed needs: its loop runs within 40 m of its own line on
        a near-perpendicular leg.
        """
        if self.lat is None:
            self._say("open a log first")
            return
        la, lo, sp = self.lat, self.lon, np.nan_to_num(self.speed, nan=0.0)
        m_lat, m_lon = metres_per_degree(self.line.lat)
        e = (lo - self.line.lon) * m_lon
        n = (la - self.line.lat) * m_lat
        d = np.hypot(e, n)
        near = np.flatnonzero(np.isfinite(d) & (d < 40.0) & (sp > 6.0))
        if not len(near):
            self._log("no pass within 40 m of the current line above 6 mph - "
                      "drag the line onto the trace first")
            self._say("nothing near the line; drag it onto the trace")
            return
        visits, start, prev = [], near[0], near[0]
        for i in list(near[1:]) + [None]:
            if i is None or i - prev > 40:
                visits.append((start, prev))
                if i is None:
                    break
                start = i
            prev = i
        hs, ks = [], []
        for a, b in visits:
            seg = np.arange(a, b + 1)
            k = int(seg[np.nanargmin(d[seg])])
            lo_i, hi_i = max(0, k - 20), min(len(e) - 1, k + 20)
            hs.append(math.degrees(math.atan2(e[hi_i] - e[lo_i],
                                              n[hi_i] - n[lo_i])) % 360.0)
            ks.append(k)
        hs = np.array(hs)

        def cmean(v):
            r = np.radians(v)
            return math.degrees(math.atan2(np.mean(np.sin(r)),
                                           np.mean(np.cos(r)))) % 360.0

        mu = cmean(hs)
        for _ in range(2):
            keep = np.abs((hs - mu + 180.0) % 360.0 - 180.0) < 50.0
            if keep.sum() < 1:
                break
            mu = cmean(hs[keep])
        keep = np.abs((hs - mu + 180.0) % 360.0 - 180.0) < 50.0
        old = self.line.heading
        self.line.heading = round(float(mu), 2)
        if self.track is None:
            # With no centreline to anchor it, put the marker at the mean
            # closest approach so the line sits on the trace.
            kk = [ks[i] for i in range(len(ks)) if keep[i]] or ks
            self.line.lat = float(np.nanmean(la[kk]))
            self.line.lon = float(np.nanmean(lo[kk]))
        sd = float(np.std((hs[keep] - mu + 180.0) % 360.0 - 180.0)) if keep.any() else 0.0
        self._log("seeded from %d of %d passes: bearing %.2f deg (sd %.2f), "
                  "was %.2f" % (int(keep.sum()), len(hs), mu, sd, old))
        err = (old - mu + 180.0) % 360.0 - 180.0
        if abs(err) > 90.0:
            self._log("  the old value was %+.1f deg out - SIGN INVERTED, so "
                      "it could not have detected a single lap" % err)
        self._sync_fields()
        self._redraw()

    # ------------------------------------------------------------ lap finding
    def find_laps(self):
        if self.lat is None:
            self._say("open a log first")
            return
        dist = None
        if self.track is not None:
            x, y = self.track.enu(self.lat, self.lon)
            dist, _lat, _ok = lt.project(self.track, x, y)
        self.cross = find_crossings(self.t, self.lat, self.lon, self.speed,
                                    self.line, dist,
                                    self.track.length if self.track else None)
        self.laps = laps_from_crossings(self.cross)
        self._log("")
        self._log("crossings the firmware would fire on: %d -> %d timed laps"
                  % (len(self.cross), len(self.laps)))
        if self.laps:
            tt = np.array([l["time"] for l in self.laps])
            sn = np.array([l["time_snapped"] for l in self.laps])
            for i, l in enumerate(self.laps):
                self._log("  lap %2d  %s   |lateral| %.1f m   bearing %.1f deg%s"
                          % (i + 1, lt.format_time(l["time"]),
                             abs(l["to"]["lateral"]), l["to"]["heading"],
                             "" if l["to"]["record"]
                             else "   counted, cannot be a best"))
            fast = [l["time"] for l in self.laps if l["to"]["record"]]
            self._log("  best %s, spread %.3f s, sd %.3f s"
                      % (lt.format_time(min(fast)) if fast else "-",
                         float(tt.max() - tt.min()), float(tt.std())))
            # The gain from interpolating the crossing instant, on these laps.
            self._log("  interpolating the crossing instant moved these laps "
                      "by %.3f s rms (max %.3f)"
                      % (float(np.sqrt(np.mean((tt - sn) ** 2))),
                         float(np.max(np.abs(tt - sn)))))
        elif self.cross:
            self._log("  crossings found but no lap passed the %.0f s floor - "
                      "the line is probably being hit twice per lap"
                      % LAP_MIN_SECONDS)
        self._redraw()

    def centreline_from_map(self):
        """Pull the circuit's centreline from OpenStreetMap.

        Three sources, tried in the order that gives the best axis:

          highway=raceway  - a real circuit, mapped down the middle of the
                             tarmac. What this is for.
          public roads     - a loop assembled from ordinary ways, for a venue
                             that is not a mapped circuit (the testbed is a
                             block of residential streets).

        Smoothing is 3 m sigma for a raceway and 8 m for roads, matching
        fetch_track's own defaults: raw OSM vertices sit where the mapper
        clicked, and the kinks between them would show up as curvature spikes
        and make the projection jitter. Smoothing also cuts corners slightly,
        which shortens the loop - the report prints both lengths so the cost is
        visible rather than silent.
        """
        lat, lon = self._map_centre()
        if lat is None:
            QtWidgets.QMessageBox.information(
                self, "Where?",
                "Open a log, or place the start/finish line, so there is a "
                "position to search around.")
            return
        name = self.name_edit.text().strip() or "new_track"
        radius, ok = QtWidgets.QInputDialog.getInt(
            self, "Search radius",
            "Metres around %.5f, %.5f to search for the circuit.\n\n"
            "A real circuit is usually found within 2500 m; too large a radius "
            "can pick up a neighbouring way instead." % (lat, lon),
            2500, 200, 20000, 100)
        if not ok:
            return
        mode, ok = QtWidgets.QInputDialog.getItem(
            self, "Source",
            "highway=raceway is the centre of the tarmac and is what you want "
            "for a circuit.\nPublic roads is for a venue OSM does not map as a "
            "raceway.",
            ["highway=raceway (a mapped circuit)",
             "public roads (a street loop)"], 0, False)
        if not ok:
            return
        raceway = mode.startswith("highway")

        self._log("")
        self._log("fetching from OpenStreetMap: %.5f, %.5f, radius %d m, %s"
                  % (lat, lon, radius, "raceway" if raceway else "roads"))
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            if raceway:
                lats, lons, src = ft.fetch_raceway(lat, lon, radius)
                sigma = 3.0
            else:
                # 1.5 km of loop, fetch_track's own default for this mode: long
                # enough to be a lap, short enough to stay on one block of
                # streets rather than wandering across a suburb.
                lats, lons, src = ft.fetch_road_loop(lat, lon, radius, 1500.0)
                sigma = 8.0
        except Exception as exc:
            QtWidgets.QApplication.restoreOverrideCursor()
            self._log("  FAILED: %s" % exc)
            QtWidgets.QMessageBox.warning(
                self, "Could not fetch",
                "%s\n\nNo internet, or nothing mapped near there. The "
                "\"from laps\" button works offline." % exc)
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

        # s = 0 goes on the line if there is one; it is re-anchored to the
        # actual crossing below, which is finer than build_track can manage.
        data = ft.build_track(name, lats, lons, src, 1.0, sigma,
                              sf_lat=self.line.lat, sf_lon=self.line.lon)
        self.track = lt.Track(data)
        L = self.track.length
        self.sectors = [round(L / 3.0, 1), round(2.0 * L / 3.0, 1)]
        self._log("  %s" % src)
        self._log("  %d points at 1.00 m, %.1f m round (raw %.1f m - smoothing "
                  "at %.0f m sigma cut %.1f m of corner)"
                  % (len(self.track.x), L, data["raw_length_m"], sigma,
                     data["raw_length_m"] - L))
        self._log("  runs %s seen from above"
                  % rotation_sense(self.track.x, self.track.y))
        self._log("  closest self-approach %.1f m -> projection window %.1f m"
                  % (self.track.min_self_approach(),
                     max(8.0, min(40.0, 0.4 * self.track.min_self_approach()))))
        if self.lat is not None:
            self._report_offset()
        self._framed = False
        self._sync_fields()
        self._redraw()
        if not self.reanchor(quiet=True):
            self._log("  the line does not cross this centreline - drag it on, "
                      "then s = 0 will follow")
        self._log("  not saved yet - press \"Save track\"")

    def _map_centre(self):
        """A position to search around: the trace if there is one, else the line."""
        if self.lat is not None and np.isfinite(self.lat).any():
            return (float(np.nanmean(self.lat)), float(np.nanmean(self.lon)))
        if self.line.lat or self.line.lon:
            return (self.line.lat, self.line.lon)
        return (None, None)

    def _report_offset(self):
        """How far the loaded trace sits from this centreline.

        The number worth seeing after fetching a map centreline: a driven lap
        should straddle it, so a median around half the track width is right
        and a median of zero would mean the centreline IS the racing line.
        """
        la, lo = self.lat, self.lon
        good = np.isfinite(la) & np.isfinite(lo)
        if good.sum() < 50:
            return
        step = max(1, int(good.sum() // 600))
        sel = np.flatnonzero(good)[::step]
        x, y = self.track.enu(la[sel], lo[sel])
        d = np.min(np.hypot(x[:, None] - self.track.x[None, ::5],
                            y[:, None] - self.track.y[None, ::5]), axis=1)
        on = d < 40.0
        if on.sum() < 20:
            self._log("  the loaded trace is nowhere near this centreline - "
                      "wrong venue, or the search found another way")
            return
        self._log("  the loaded trace sits %.1f m from it (median of %d "
                  "on-track fixes, p95 %.1f m)"
                  % (float(np.median(d[on])), int(on.sum()),
                     float(np.percentile(d[on], 95))))

    def build_centreline(self):
        if not self.laps:
            self.find_laps()
        if not self.laps:
            QtWidgets.QMessageBox.information(
                self, "No laps",
                "No laps were found with the current line, so there is nothing "
                "to average.\n\nDrag the line onto the trace, press \"Seed "
                "line from log\" to measure its bearing, then \"Find laps\".")
            return
        built = centreline_from_laps(self.lat, self.lon, self.laps)
        if built is None:
            QtWidgets.QMessageBox.warning(self, "Could not build",
                                          "The laps were too short to average.")
            return
        x, y, lat0, lon0, used, spacing, sigma = built
        lats, lons = ft.to_geodetic(x, y, lat0, lon0)
        name = self.name_edit.text().strip() or "new_track"
        data = ft.build_track(
            name, lats, lons,
            "driven: %d laps of %s" % (used, os.path.basename(self.path or "")),
            spacing, sigma, sf_lat=self.line.lat, sf_lon=self.line.lon)
        self.track = lt.Track(data)
        L = self.track.length
        self.sectors = [round(L / 3.0, 1), round(2.0 * L / 3.0, 1)]
        self._log("")
        self._log("built %r from %d laps: %d points at %.2f m, %.1f m round, "
                  "%s from above" % (name, used, len(self.track.x),
                                     self.track.spacing, L,
                                     rotation_sense(self.track.x,
                                                    self.track.y)))
        self._log("  s = 0 is %+.2f m along the line, %+.2f m across it"
                  % s0_offset(self.track, self.line))
        self._log("  closest self-approach %.1f m -> projection window %.1f m"
                  % (self.track.min_self_approach(),
                     max(8.0, min(40.0, 0.4 * self.track.min_self_approach()))))
        self._framed = False
        self._sync_fields()
        self._redraw()
        # build_track() rotates to the nearest point to the MARKER; re-anchor
        # to the actual crossing, which is finer and is what the delta needs.
        self.reanchor(quiet=True)
        self._log("  not saved yet - press \"Save track\"")

    def reanchor(self, quiet=False):
        """Roll the centreline so s = 0 sits where the line crosses it.

        Anchored to the CROSSING, not to the line's marker. The marker is on the
        paint and the centreline is where cars drive, so the two are never quite
        the same place - and the gap between them is pure error in the
        predictive delta, which compares the car at the crossing against the
        reference indexed from s = 0.

        A roll, not a resample: `np.roll` is a permutation, so this is lossless
        and can be done as often as the line moves without the curve degrading.
        The cost is that s = 0 lands on the nearest VERTEX to the crossing
        rather than exactly on it - under half the point spacing, 0.5 m on these
        tracks - and the residual is reported.

        `s` is recomputed from the rolled geometry rather than shifted
        arithmetically, so it stays exactly consistent with the point spacing;
        same reason fetch_track.reverse_track() recomputes it.

        Sector boundaries move with it. They are distances from the OLD origin,
        so each has to shift by the same amount the origin did, or re-anchoring
        would silently relocate every sector.
        """
        if self.track is None:
            if not quiet:
                self._say("select or build a centreline first")
            return False
        trk = self.track
        hit = line_crossing(trk, self.line)
        if hit is None:
            if not quiet:
                self._log("")
                self._log("the line does not cross the centreline in the "
                          "direction of travel and within its half-width, so "
                          "there is nothing to anchor to.")
                self._log("  drag the line onto the centreline, or check its "
                          "bearing - a line more than 90 deg out crosses the "
                          "wrong way round.")
                self._say("the line does not cross the centreline")
            return False
        s_cross, lat_cross, _i = hit
        i0 = int(round(s_cross / trk.spacing)) % len(trk.x)
        if i0 == 0:
            if not quiet:
                self._log("")
                self._log("s = 0 already sits on the crossing (%+.2f m)"
                          % s0_offset(trk, self.line)[0])
            return True
        shift_m = float(trk.s[i0])

        d = dict(trk.data)
        for key in ("x", "y", "lat", "lon"):
            d[key] = list(np.roll(np.asarray(trk.data[key], float), -i0))
        x = np.asarray(d["x"], float)
        y = np.asarray(d["y"], float)
        seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
        d["s"] = [round(float(v), 2)
                  for v in np.concatenate([[0.0], np.cumsum(seg)[:-1]])]
        d["length_m"] = round(float(seg.sum()), 2)
        d["anchored_to_start_finish"] = True

        L = d["length_m"]
        moved = [round((v - shift_m) % L, 1) for v in self.sectors if v > 0.0]
        before = s0_offset(trk, self.line)[0]
        self.track = lt.Track(d, path=trk.path)
        self.track.start_finish = trk.start_finish
        self.sectors = (sorted(moved) + [0.0, 0.0])[:2]
        after, across = s0_offset(self.track, self.line)

        if not quiet:
            self._log("")
            self._log("re-anchored to the crossing: vertex %d is now s = 0 "
                      "(rolled back %.1f m)" % (i0, shift_m))
            self._log("  s = 0 to the line: %+.1f m -> %+.2f m along, "
                      "%+.2f m across" % (before, after, across))
            self._log("  the crossing itself is %.1f m off the marker, so "
                      "anchoring to the marker would have been that far out"
                      % abs(lat_cross))
            self._log("  lap length %.2f m -> %.2f m (same geometry, "
                      "re-indexed)" % (trk.length, self.track.length))
            if self.sectors and any(v > 0 for v in self.sectors):
                self._log("  sectors carried with it: %s"
                          % ", ".join("%.1f m" % v for v in self.sectors
                                      if v > 0))
            self._log("  NOT SAVED YET - press \"Save track\"")
            self._say("re-anchored s=0 to the crossing; save to keep it")
        self._framed = False
        self._sync_fields()
        self._redraw()
        return True

    def _auto_anchor(self):
        """Re-anchor after the line has been moved, and report it in full.

        Called when a drag FINISHES or a field is committed, never during a
        drag: the roll itself is lossless, but re-running it per mouse-move
        would redraw the whole centreline forty times a second for no reason.

        THIS IS THE ONLY WAY S = 0 GETS RE-ANCHORED BY HAND NOW. There was a
        "Re-anchor s=0" button beside "Draw centreline" and it has gone,
        because by the time anyone could reach it the work had already
        happened - every path that moves the line comes through here, and the
        eight venues in gui/tracks all load within half a point spacing of
        their own crossing. A button whose job is already done teaches the
        wrong thing, which is that anchoring is a step you have to remember.

        It reports in FULL rather than quietly, which is what the button was
        still worth: how far the crossing is from the line's marker is a
        number shown nowhere else, and "NOT SAVED YET" matters just as much
        when the roll was automatic.
        """
        if self.track is None or self._updating:
            return
        before = s0_offset(self.track, self.line)[0]
        if abs(before) < 0.75 * self.track.spacing:
            return                      # already as close as a vertex allows
        if line_crossing(self.track, self.line) is None:
            # Quiet on purpose. A spin box commits on every keystroke, so a
            # latitude typed one digit at a time passes through positions
            # nowhere near the curve, and reanchor() would explain itself at
            # each of them. The callers that have a REASON to care - cl_apply,
            # the end of a trace, build-from-laps - ask quietly and print
            # their own line, and "Verify against log" reports it as a
            # finding.
            return
        self.reanchor()

    # ------------------------------------------------------------ verification
    def verify(self):
        """Would the CAR time laps with this track? Checked, not assumed.

        This is the step that would have caught Chuckwalla. Its start/finish
        bearing shipped 97 degrees out for four sessions and timed zero laps,
        and nothing anywhere said so - the firmware's crossing test is a sign
        change in `along`, so a bearing past 90 degrees out simply never fires.
        There is no error to read, no warning light, and the car reports
        "track -1" exactly as it would if the driver had never crossed the line.

        So the checks here are the car's own arithmetic, run against a real log:
        the same lineGeometry(), the same `-` to `+` test, the same half-width
        and speed gates, the same arming latch. If it says a log produces ten
        laps, the car produces ten laps.

        Every finding is PASS, WARN or FAIL, and every FAIL names its fix. A
        WARN will still work - it is a repeatability cost, not a failure.
        """
        self.report.clear()
        name = self.name_edit.text().strip() or "(unnamed)"
        fixes = []

        def ok_(msg):
            self._log("  PASS  " + msg)

        def warn(msg, fix=None):
            self._log("  WARN  " + msg)
            if fix:
                fixes.append(("WARN", fix))

        def fail(msg, fix):
            self._log("  FAIL  " + msg)
            fixes.append(("FAIL", fix))

        self._log("=" * 60)
        self._log("VERIFY  %s" % name)
        self._log("=" * 60)
        self._log("Checks whether the CAR would time laps with this track, by")
        self._log("running the firmware's own crossing test over a real log.")
        self._log("")
        self._log("It needs two things to say anything useful:")
        self._log("  1. a start/finish line - position, bearing, half-width")
        self._log("  2. a log that drove past it  (\"Open log...\")")
        self._log("A centreline is optional for TIMING; it only sets the")
        self._log("distance axis the predictive delta is indexed by.")
        self._log("")

        # ---------------------------------------------------- centreline
        self._log("-" * 60)
        self._log("CENTRELINE   (the distance axis)")
        self._log("-" * 60)
        if self.track is None:
            self._log("  none selected. Lap TIMING does not need one; without")
            self._log("  it the car integrates ground speed instead, which")
            self._log("  costs about 1 m of lap-to-lap repeatability.")
            warn("no centreline",
                 "optional: pick a track in the Track combo, or place the "
                 "line and press \"Build centreline from laps\"")
        else:
            trk = self.track
            self._log("  %d points, %.3f m spacing, %.1f m round, loaded from"
                      % (len(trk.x), trk.spacing, trk.length))
            self._log("  %s" % (trk.path or "(built in memory, not saved)"))
            ok_("runs %s seen from above" % rotation_sense(trk.x, trk.y))

            app = trk.min_self_approach()
            win = max(8.0, min(40.0, 0.4 * app))
            if win > 0.5 * app:
                fail("the projection window (%.1f m) is wider than half the "
                     "track's closest self-approach (%.1f m), so a noisy fix "
                     "can snap onto the wrong leg and move the distance axis "
                     "by hundreds of metres" % (win, app),
                     "rebuild the centreline - this one doubles back on "
                     "itself too tightly")
            else:
                ok_("self-approach %.1f m vs a %.1f m search window" % (app, win))

            d0, q0 = s0_offset(trk, self.line)
            if abs(d0) > 10.0:
                fail("s = 0 is %+.1f m ALONG the line from where the lap is "
                     "timed, so every delta compares the car at one place "
                     "against the reference at another" % d0,
                     "move the start/finish marker onto the centreline at "
                     "s = 0, or rebuild the centreline with the line where "
                     "it is now")
            else:
                ok_("s = 0 sits %+.2f m along the line, %+.2f m across it "
                    "(across does not matter - the marker is on the paint, "
                    "the centreline is where cars drive)" % (d0, q0))

            tangent = self._centreline_tangent()
            err = (self.line.heading - tangent + 180.0) % 360.0 - 180.0
            if abs(err) > 90.0:
                fail("the line's bearing is %+.1f deg from the centreline's "
                     "own tangent at s = 0 (%.2f deg) - past 90, which means "
                     "`along` runs BACKWARDS across the line and no crossing "
                     "can ever fire" % (err, tangent),
                     "press \"Seed line from log\" to measure the bearing "
                     "from a log, or add 180 to it by hand")
            elif abs(err) > 45.0:
                warn("the line's bearing is %+.1f deg from the centreline "
                     "tangent, beyond the car's own 45 deg boot check. It "
                     "will still fire; the car will complain at boot."
                     % err,
                     "worth re-measuring with \"Seed line from log\"")
            else:
                ok_("bearing agrees with the centreline tangent to %+.1f deg"
                    % err)

            n = min(UPLOAD_MAX_POINTS, len(trk.x))
            _x, _y, sp = decimate_for_upload(trk)
            ok_("uploads as %d points at %.2f m, written to /TRACKS/%s on the "
                "car's card (it holds %d)"
                % (n, sp, export_trk.short_name(trk.name, set()),
                   UPLOAD_MAX_POINTS))

        # -------------------------------------------- the line itself
        self._log("")
        self._log("-" * 60)
        self._log("START/FINISH LINE   (what actually times a lap)")
        self._log("-" * 60)
        self._log("  %.7f, %.7f   bearing %.2f deg   half-width %.1f m"
                  % (self.line.lat, self.line.lon, self.line.heading,
                     self.line.half_width))
        self._log("  bearing is the direction CARS TRAVEL across the line,")
        self._log("  not the direction the painted line runs - those are 90")
        self._log("  deg apart, and mixing them up is the Chuckwalla bug.")
        if not (2.0 <= self.line.half_width <= 200.0):
            fail("the car refuses a half-width outside 2..200 m",
                 "set Half-width between 2 and 200 m")
        else:
            ok_("half-width is inside the car's 2..200 m range")

        # ------------------------------------------------ against a log
        self._log("")
        self._log("-" * 60)
        self._log("AGAINST A LOG   (the firmware's own crossing test)")
        self._log("-" * 60)
        if self.lat is None:
            self._log("  NO LOG LOADED - so the bearing has not been checked")
            self._log("  against anything anyone drove. This is exactly how")
            self._log("  Chuckwalla shipped 97 deg out.")
            fail("nothing to check the line against",
                 "press \"Open log...\" and pick a CSV from a session that "
                 "drove this circuit, then Verify again")
        else:
            dist = None
            if self.track is not None:
                x, y = self.track.enu(self.lat, self.lon)
                dist = lt.project(self.track, x, y)[0]
            self.cross = find_crossings(self.t, self.lat, self.lon,
                                        self.speed, self.line, dist,
                                        self.track.length if self.track
                                        else None)
            self.laps = laps_from_crossings(self.cross)
            self._log("  %s" % os.path.basename(self.path or "the log"))
            self._log("  %d crossings would fire, giving %d timed laps"
                      % (len(self.cross), len(self.laps)))

            if not self.cross:
                near = self._nearest_pass()
                if near is None:
                    fail("not one crossing, and the trace never comes within "
                         "200 m of the line - this log is probably from a "
                         "different venue",
                         "load a log from THIS circuit, or drag the line onto "
                         "the trace shown on the map")
                else:
                    d, hdg = near
                    err = (self.line.heading - hdg + 180.0) % 360.0 - 180.0
                    self._log("  closest the trace comes is %.0f m, driving "
                              "%.1f deg there" % (d, hdg))
                    if d > self.line.half_width:
                        fail("the trace passes %.0f m away but the half-width "
                             "is only %.1f m, so it never enters the gate"
                             % (d, self.line.half_width),
                             "drag the red marker onto the trace, or widen "
                             "Half-width past %.0f m" % d)
                    elif abs(err) > 90.0:
                        fail("the bearing is %+.0f deg out, so every pass "
                             "reads + to - and the car's - to + test cannot "
                             "see it" % err,
                             "press \"Seed line from log\" - it measures the "
                             "bearing as a circular mean over every pass "
                             "(%.1f deg here)" % hdg)
                    else:
                        fail("the trace reaches the line but no crossing "
                             "fired - most likely it only crossed at "
                             "walking pace and never pulled away",
                             "check the log actually drove past at speed")
            else:
                hs = np.array([c["heading"] for c in self.cross])
                r = np.radians(hs)
                mu = math.degrees(math.atan2(np.mean(np.sin(r)),
                                             np.mean(np.cos(r)))) % 360.0
                err = (self.line.heading - mu + 180.0) % 360.0 - 180.0
                cos = math.cos(math.radians(err))
                self._log("  cars drove %.2f deg across it, over %d passes"
                          % (mu, len(hs)))
                if cos <= 0.0:
                    fail("the line's bearing is %+.1f deg from that, cos = "
                         "%+.3f - NEGATIVE, so the crossings fire the wrong "
                         "way round" % (err, cos),
                         "press \"Seed line from log\"")
                elif abs(err) > 30.0:
                    warn("the line's bearing is %+.1f deg from what was "
                         "driven, so it is skewed: a car %d m to one side "
                         "crosses %.1f m earlier or later (tan %.0f deg)"
                         % (err, 1, abs(math.tan(math.radians(err))),
                            abs(err)),
                         "press \"Seed line from log\" to square it up")
                else:
                    ok_("bearing is %+.1f deg from what was driven, cos "
                        "%+.3f" % (err, cos))

                lat_m = np.abs([c["lateral"] for c in self.cross])
                if lat_m.max() > 0.8 * self.line.half_width:
                    warn("crossings reach %.1f m off the marker against a "
                         "%.1f m half-width - within 20%% of the edge, so a "
                         "wider line than usual would miss a lap"
                         % (lat_m.max(), self.line.half_width),
                         "widen Half-width to about %.0f m"
                         % (1.5 * lat_m.max()))
                else:
                    ok_("crossings sit %.1f m off the marker at worst, inside "
                        "a %.1f m half-width"
                        % (lat_m.max(), self.line.half_width))

            if self.laps:
                tt = np.array([l["time"] for l in self.laps])
                fast = [l["time"] for l in self.laps if l["to"]["record"]]
                ok_("laps: best %s, median %s, sd %.3f s"
                    % (lt.format_time(min(fast)) if fast else "-",
                       lt.format_time(float(np.median(tt))),
                       float(tt.std())))
            elif self.cross:
                fail("crossings fire but no lap passed the car's %.0f s "
                     "floor - the line is probably being hit twice a lap"
                     % LAP_MIN_SECONDS,
                     "narrow Half-width, or move the marker off the part of "
                     "the circuit that doubles back past it")

        # ---------------------------------------------------- sectors
        self._log("")
        self._log("-" * 60)
        self._log("SECTORS")
        self._log("-" * 60)
        b = [v for v in self.sectors if v > 0.0]
        if self.track is None:
            self._log("  need a centreline to place sectors against")
        elif not b:
            self._log("  none set - the car reports one sector for the lap")
        else:
            L = self.track.length
            self._log("  %s" % ", ".join("%.1f m (%.1f%%)" % (v, 100.0 * v / L)
                                         for v in b))
            if sorted(b) != b or b[-1] >= L:
                fail("the car refuses boundaries that do not increase from "
                     "zero and sit inside the lap",
                     "drag the yellow diamonds so sector 1 comes before "
                     "sector 2, both inside %.0f m" % L)
            else:
                ok_("increase from zero and sit inside the lap")

        # ---------------------------------------------------- the verdict
        bad = [f for lvl, f in fixes if lvl == "FAIL"]
        soft = [f for lvl, f in fixes if lvl == "WARN"]
        self._log("")
        self._log("=" * 60)
        if bad:
            self._log("VERDICT: NOT USABLE - %d thing%s to fix"
                      % (len(bad), "" if len(bad) == 1 else "s"))
            self._log("=" * 60)
            for i, f in enumerate(bad, 1):
                self._log("  %d. %s" % (i, f))
        else:
            self._log("VERDICT: USABLE")
            self._log("=" * 60)
            if self.laps:
                self._log("  The car would time %d laps on this log."
                          % len(self.laps))
            self._log("  \"Save track\" writes the line and the sectors into")
            self._log("  the track's own json, where every tab reads them,")
            self._log("  and then the card file for the car's SD card.")
        if soft:
            self._log("")
            self._log("  Worth doing, but it will work without:")
            for f in soft:
                self._log("    - %s" % f)
        self._say("verify: %s" % ("usable" if not bad
                                  else "%d problem(s) - see the report"
                                  % len(bad)))
        self._redraw()
        return not bad

    def _nearest_pass(self):
        """Closest the trace gets to the line, and the heading there.

        Only asked when NO crossing fired, because "it never went near the
        line" and "it went straight through backwards" need completely
        different fixes and the distance is what separates them.
        """
        if self.lat is None:
            return None
        m_lat, m_lon = metres_per_degree(self.line.lat)
        e = (self.lon - self.line.lon) * m_lon
        n = (self.lat - self.line.lat) * m_lat
        d = np.hypot(e, n)
        sp = np.nan_to_num(self.speed, nan=0.0)
        m = np.isfinite(d) & (sp > 3.0)
        if not m.any():
            return None
        k = int(np.flatnonzero(m)[np.nanargmin(d[m])])
        if d[k] > 200.0:
            return None
        a, b = max(0, k - 20), min(len(e) - 1, k + 20)
        hdg = math.degrees(math.atan2(e[b] - e[a], n[b] - n[a])) % 360.0
        return float(d[k]), hdg


    # ------------------------------------------------------------ persistence
    def write_card_file(self, after_save=False):
        """Write this venue's .TRK for the car's card, through export_trk.

        FROM THE SAVED FILE, not from what is on screen. The exporter reads the
        json, and that is deliberate: the json is the master that every other
        tab and the firmware table generator read, so a card file written from
        unsaved edits would be the one copy of this venue that disagreed with
        all of them. If the two differ, this says so and stops.

        `after_save` means `save_track` is calling, having just written that
        json. Every guard below is then unreachable in the ordinary case -
        which is the point of chaining them to one button - so if one IS
        reached it is no longer the user's cue to press something else: the
        save did not round-trip, and the message says that instead. Returns
        the card file's path, or None if nothing was written.
        """
        if self.track is None:
            QtWidgets.QMessageBox.information(
                self, "Nothing to write",
                "Select a track first. A card file is one venue's "
                "centreline, line and sectors, so there has to be a venue.")
            return None
        import export_trk
        saved = None
        try:
            saved = lt.Track.load(self.track.name)
        except (OSError, FileNotFoundError) as exc:
            if after_save:
                self._log("")
                self._log("CARD FILE not written: the json that was just "
                          "saved could not be read back (%s)." % exc)
                self._log("  the json IS saved - this is the card file only.")
                return None
            QtWidgets.QMessageBox.warning(
                self, "Save the track first",
                "There is no saved file for %r yet (%s).\n\n"
                "\"Save track\" writes it; this writes the card file from "
                "it." % (self.track.name, exc))
            return None
        # Unsaved edits are the one failure mode worth refusing outright: a
        # card file whose line differs from the json is invisible until a lap
        # is timed against the wrong one.
        # TO A TOLERANCE, not exactly. The editor holds sectors rounded to
        # 0.1 m for display and the file keeps two decimals, so exact equality
        # refused every time - and a refusal that always fires is a button
        # that does not work. 0.2 m of sector and 0.01 degrees of bearing are
        # both far below anything that changes a lap time and far above the
        # rounding.
        pending = []
        # Against WHAT THE EXPORTER WOULD WRITE, not against the saved
        # start/finish block - because a venue with no saved line gets the
        # centreline's tangent instead, and comparing against an absent block
        # found no difference however far the line on screen had been dragged.
        # Every venue fetched from OSM is in exactly that state.
        if self.line is not None:
            lat, lon, hdg, half, _measured = export_trk.venue_line(saved)
            if abs(((hdg - self.line.heading + 180.0) % 360.0) - 180.0) > 0.01 \
                    or abs(lat - self.line.lat) > 1e-7 \
                    or abs(lon - self.line.lon) > 1e-7 \
                    or abs(half - self.line.half_width) > 0.05:
                pending.append("the start/finish line")
        was = saved.sector_bounds()
        now = [v for v in self.sectors if v > 0.0]
        if len(was) != len(now) or any(abs(a - b) > 0.2
                                       for a, b in zip(was, now)):
            pending.append("the sectors")
        # The GEOMETRY, not just the point count. Counting was enough while a
        # centreline could only be re-fetched or rebuilt, which always changed
        # the count; now it can be corrected by hand, and a hand edit can move
        # a corner metres while leaving the count identical. A card file whose
        # curve differs from the json is the kind of disagreement that only
        # shows up as a lap distance that does not match the one on the bench.
        if len(saved.x) != len(self.track.x):
            pending.append("the centreline")
        elif len(saved.x):
            moved = ce.deviation(saved.x, saved.y,
                                 self.track.x, self.track.y)[0]
            if moved > 0.1:
                pending.append("the centreline (by %.2f m)" % moved)
        if pending:
            if after_save:
                # Not an instruction - a defect report. The json was written a
                # moment ago from these very values, so a difference here means
                # the save dropped something, and pressing anything again will
                # not help.
                QtWidgets.QMessageBox.warning(
                    self, "The save did not round-trip",
                    "%s on screen still differ(s) from %s.json, which was "
                    "just written from them.\n\n"
                    "The json is saved; the card file was NOT written, "
                    "because it would have carried a different venue from "
                    "every other tab. This is a bug in the save, not "
                    "something to retry."
                    % (" and ".join(pending), self.track.name))
                self._log("")
                self._log("CARD FILE not written: %s still differ(s) from the "
                          "json just saved." % " and ".join(pending))
                return None
            QtWidgets.QMessageBox.warning(
                self, "Unsaved changes",
                "%s on screen differ(s) from %s.json.\n\n"
                "The card file is written from the saved json, so save the "
                "track first - otherwise the card would carry a different "
                "venue from every other tab."
                % (" and ".join(pending), self.track.name))
            return None
        out_dir = os.path.join(paths.master_dir("tracks"),
                               export_trk.DEFAULT_OUT)
        try:
            os.makedirs(out_dir, exist_ok=True)
            taken = set(f.upper() for f in os.listdir(out_dir)
                        if f.upper().endswith(".TRK"))
            taken.discard(export_trk.short_name(saved.name, set()))
            res = export_trk.export(saved, out_dir, taken)
            ok, lines = export_trk.check(res, saved)
        except (OSError, ValueError) as exc:
            QtWidgets.QMessageBox.warning(
                self, "Could not write the card file",
                "%s\n\nThe track's json %s."
                % (exc, "IS saved" if after_save else "is unaffected"))
            return None
        self._log("")
        self._log("CARD FILE %s" % res["path"])
        self._log("  %d points, %.1f m, %.1f kB, window %d points"
                  % (res["points"], res["length"], res["bytes"] / 1024.0,
                     res["window"]))
        self._log("  line %.2f deg%s, %.1f m from the nearest centreline point"
                  % (res["heading"],
                     "" if res["measured"] else " (PROVISIONAL - no measured "
                     "line saved for this venue)", res["line_off"]))
        self._log("  sectors %s"
                  % (", ".join("%.1f m" % v for v in res["sectors"])
                     or "none - the whole lap is sector 1"))
        self._log("  read back: %s" % ("verified" if ok else "FAILED"))
        for line in lines:
            self._log("    %s" % line)
        self._log("  copy it to the ROOT of the car's card.")
        return res["path"]

    def save_track(self):
        """Write the line and the sectors into the track's own json file,
        then write the car's card file from it.

        IN PLACE, into the file the track was loaded from, keeping every field
        this editor does not model. Everything that reads a track - Lap
        Analysis, the Live tab, the firmware table generator, the upload - goes
        through laptiming.Track, so writing it here is what makes an edit stick
        everywhere instead of lasting until the next selection.

        It does NOT write a `<name>_rev` companion. It used to, which was wrong
        twice over: it invented a track nobody asked for, and the reverse
        direction is a separate venue entry with its own driven bearing - the
        editor has no business guessing it from this one. Build the reverse with
        `fetch_track.py --reverse` and then measure its line here like any
        other.
        """
        if self.track is None:
            QtWidgets.QMessageBox.information(
                self, "Nothing to save",
                "Select a track, or build a centreline from a log first.\n\n"
                "The start/finish line and the sectors are saved INTO a "
                "track's file, so there has to be a track to save them into.")
            return
        name = self.name_edit.text().strip()
        if not name:
            self._say("give the track a name")
            return
        renamed = (name != self.track.name)
        self.track.name = name
        # The centreline arrays go back too, not just the line: re-anchoring
        # and "Build centreline from laps" both change the geometry, and saving only
        # the line would leave the file describing a different curve from the
        # one on screen.
        self.track.data["x"] = [round(float(v), 2) for v in self.track.x]
        self.track.data["y"] = [round(float(v), 2) for v in self.track.y]
        self.track.data["lat"] = [round(float(v), 7) for v in self.track.lat]
        self.track.data["lon"] = [round(float(v), 7) for v in self.track.lon]
        self.track.data["s"] = [round(float(v), 2) for v in self.track.s]
        self.track.data["length_m"] = round(float(self.track.length), 2)
        self.track.data["count"] = int(len(self.track.x))
        self.track.data["spacing_m"] = float(self.track.spacing)
        self.track.data["origin"] = {"lat": self.track.lat0,
                                     "lon": self.track.lon0}
        self.track.start_finish = {
            "lat": round(self.line.lat, 8),
            "lon": round(self.line.lon, 8),
            "heading_deg": round(self.line.heading, 3),
            "half_width_m": round(self.line.half_width, 2),
        }
        self.track.set_sectors([v for v in self.sectors if v > 0.0])
        try:
            # A rename is a new file, not a move: the old one may be the
            # shipped copy and may well be referenced elsewhere.
            path = self.track.save(
                os.path.join(paths.master_dir("tracks"), "%s.json" % name)
                if renamed else None)
        except OSError as exc:
            QtWidgets.QMessageBox.warning(self, "Could not save", str(exc))
            return
        self._fill_tracks()
        self._notify_tracks_changed()
        i = self.track_combo.findData(name)
        if i >= 0:
            self.track_combo.blockSignals(True)
            self.track_combo.setCurrentIndex(i)
            self.track_combo.blockSignals(False)
        self._log("")
        self._log("SAVED to %s" % path)
        self._log("  start/finish  %.7f, %.7f  %.2f deg  half-width %.1f m"
                  % (self.line.lat, self.line.lon, self.line.heading,
                     self.line.half_width))
        self._log("  sectors       %s"
                  % (", ".join("%.1f m" % v for v in
                               self.track.sector_bounds()) or "none"))
        self._log("  every tab reads these from the file now, and so does")
        self._log("  \"Upload to car\" - which writes it into the venue's")
        self._log("  .TRK file in /TRACKS, the only place the car reads it.")
        # And the card file, from the json that was just written. These were
        # two buttons whose ORDER mattered, which is a thing to get wrong
        # rather than a choice to make: the card file is built from the saved
        # json, so pressing the other one first refused, and saving without
        # pressing it at all left the card carrying the old venue - invisible
        # until a lap was timed against the wrong line. The json is still
        # written first and is still the master; nothing about the export
        # changed except who calls it.
        card = self.write_card_file(after_save=True)
        self._say("saved %s%s" % (os.path.basename(path),
                                  " and %s" % os.path.basename(card)
                                  if card else " (card file NOT written)"))

    def _notify_tracks_changed(self):
        """Tell the rest of the app that the track LIST changed.

        Lap Analysis and the Live tab build their venue combos once, at
        construction. A delete would leave them listing a venue whose file is
        no longer there - and a RENAME has had the same hole in it all along,
        offering the old name and raising FileNotFoundError from inside a
        signal handler when it was chosen. The Estimator tab needs nothing: it
        enumerates `Track.available()` afresh every time it searches a log for
        a venue.
        """
        cb = getattr(self, "tracks_changed", None)
        if cb is None:
            return
        try:
            cb()
        except Exception as exc:                  # a stale tab is not fatal
            self._log("  (could not refresh the other tabs: %s)" % exc)

    def _card_files_for(self, name):
        """Card files in gui/tracks/sd that declare this venue.

        By the VENUE line in the header, not by rebuilding the 8.3 name:
        short_name() mangles words to fit the budget and numbers collisions,
        so `testbed_rev` is TESTBREV.TRK and could have been TESTBRE2.TRK.
        The header is what the CAR reads to decide which venue a file holds,
        so it is what decides here too.
        """
        import export_trk

        out = []
        d = os.path.join(paths.master_dir("tracks"), export_trk.DEFAULT_OUT)
        if not os.path.isdir(d):
            return out
        for f in sorted(os.listdir(d)):
            if not f.upper().endswith(".TRK"):
                continue
            p = os.path.join(d, f)
            try:
                with open(p) as fh:
                    for raw in fh:
                        line = raw.strip()
                        if line.upper().startswith("XY"):
                            break          # header over, no VENUE in it
                        if line.upper().startswith("VENUE "):
                            if line[6:].strip() == name:
                                out.append(p)
                            break
            except OSError:
                continue
        return out

    def delete_track(self):
        """Take a venue out of gui/tracks/, recoverably.

        A saved centreline can be wrong - traced off the imagery in the wrong
        place, fetched for the wrong junction, or simply a duplicate - and
        every venue list in the app is built from that one directory, so a bad
        one follows you into Lap Analysis, the Live tab, the estimator's venue
        search and the .TRK exporter. Two plausible candidates for the same
        circuit is also the condition that makes an auto-pick pick wrong.

        RENAMED, NOT UNLINKED. `<name>.json.deleted` sits beside the original
        and the report pane prints the path, for two reasons: what makes a
        centreline "bad" is a judgement made in front of a map, and judgements
        get revised; and that same file carries the hand-measured start/finish
        line, which is a session's work of its own and not what anybody means
        to throw away along with a bad trace.

        The card file goes with it. A .TRK left in gui/tracks/sd for a venue
        with no master is exactly the disagreement "Save track" refuses to
        create, and it would be copied onto a card by the next person who
        syncs that directory.

        Three things it deliberately does not do:
          - reference laps that name the venue are LISTED, never deleted;
          - nothing is sent to the car, and nothing on its card is touched;
          - nothing ever cleans up a `.json.deleted`.
        """
        if self.track is None:
            QtWidgets.QMessageBox.information(
                self, "Nothing to delete",
                "Choose the venue in the Track list first.\n\n"
                "This deletes a SAVED venue - the json in gui/tracks - so "
                "there has to be one selected.")
            return
        name = self.track.name
        path = self.track.path or paths.find("tracks", "%s.json" % name)
        if not path or not os.path.exists(path):
            QtWidgets.QMessageBox.information(
                self, "Nothing to delete",
                "%r has no file in gui/tracks, so there is nothing on disk "
                "to remove.\n\nA centreline that has only been drawn or "
                "built is not saved until \"Save track\" writes it - "
                "selecting another venue is enough to be rid of this one."
                % name)
            return

        cards = self._card_files_for(name)
        refs = self._cl_refs_for_track()
        info = ["This moves aside, renamed rather than unlinked:", "",
                "  " + path]
        info += ["  %s   (card file)" % p for p in cards]
        info += ["", "%d centreline points, %.1f m, %s"
                 % (len(self.track.x), self.track.length,
                    "start/finish measured" if self.track.start_finish
                    else "no start/finish measured")]
        if refs:
            info += ["",
                     "%d reference lap(s) name this venue and are NOT "
                     "touched:" % len(refs),
                     "  " + ", ".join(refs),
                     "They will not load again until a venue of this name "
                     "does."]
        info += ["",
                 "The car is not told. Its copy in /TRACKS stays until you "
                 "remove it there - \"TRK CLEAR <name>\" over the radio, or "
                 "with the card in a reader."]
        ans = QtWidgets.QMessageBox.question(
            self, "Delete track",
            "Delete the venue %r?\n\n%s" % (name, "\n".join(info)),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No)
        if ans != QtWidgets.QMessageBox.Yes:
            self._say("kept %s" % name)
            return

        self._cl_stop()                  # an edit of a deleted venue is moot
        moved = []
        try:
            for p in [path] + cards:
                moved.append((p, _move_aside(p)))
        except OSError as exc:
            # ALL OR NOTHING. A json gone with its card file left behind is a
            # venue the card still carries and nothing on the PC describes -
            # the one state every writer in this file exists to prevent.
            for src, dst in reversed(moved):
                try:
                    os.replace(dst, src)
                except OSError:
                    pass
            QtWidgets.QMessageBox.warning(
                self, "Could not delete",
                "%s\n\nNothing was deleted - whatever had already moved was "
                "put back." % exc)
            return

        self._fill_tracks()
        self._track_changed()            # drops the deleted venue from the tab
        # In this order: the status bar says "deleted X", and then the tabs
        # that lost a SELECTED venue get to replace that with something more
        # urgent - "Lap Analysis now reads a different circuit". The reverse
        # order buried the warning under the acknowledgement.
        self._say("deleted %s" % name)
        self._notify_tracks_changed()
        self._log("")
        self._log("DELETED %s" % name)
        for src, dst in moved:
            self._log("  %s" % src)
            self._log("    -> %s" % os.path.basename(dst))
        self._log("  renamed, not unlinked - rename one back to restore it.")
        if refs:
            self._log("  left alone: %d reference lap(s) for %s - %s"
                      % (len(refs), name, ", ".join(refs)))
        self._log("  the car is not told: if it is still carrying this venue,")
        self._log("  send \"TRK CLEAR %s\" or delete its .TRK from" % name)
        self._log("  /TRACKS with the card in a reader.")

    # --------------------------------------------------------- offline tiles
    def _tile_plan(self, ftl, mv):
        """Work out what to download, fitting the view first if need be.

        Returns (plan, info, probe_detail) or None if the user backed out.

        THE VIEW IS AN INPUT, not a detail. The overview layer is literally
        "every tile in the current view at the current zoom", so a track
        hanging off the edge means no overview tiles on that side - and the
        failure would show up at the track, which is the one place it cannot
        be fixed. So this measures it and refuses to guess.
        """
        lat, lon = self.track.lat, self.track.lon
        tx, ty = mv.lonlat_to_meters_array(lon, lat)
        (xlo, xhi), (ylo, yhi) = self.plot.viewRange()
        out = int(np.sum((tx < xlo) | (tx > xhi) | (ty < ylo) | (ty > yhi)))
        if out:
            ans = QtWidgets.QMessageBox.question(
                self, "Fit the view first?",
                "%d of this track's %d centreline points are outside the "
                "current view (%.0f%% of the lap).\n\n"
                "The view at its current zoom IS the overview layer, so "
                "whatever is off the edge would have no tile at all to fall "
                "back on - and you would find that out at the track.\n\n"
                "Fit the view to the whole track and carry on?"
                % (out, len(tx), 100.0 * out / len(tx)),
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.Yes)
            if ans != QtWidgets.QMessageBox.Yes:
                self._say("nothing downloaded - zoom out until the whole "
                          "track is in view")
                return None
            self.plot.setRange(xRange=(float(tx.min()), float(tx.max())),
                               yRange=(float(ty.min()), float(ty.max())),
                               padding=0.08)
            QtWidgets.QApplication.processEvents()
            (xlo, xhi), (ylo, yhi) = self.plot.viewRange()

        # The zoom AFTER any refit, and from the same expression mapview uses
        # to choose what to draw, so "the current zoom level" means the level
        # on screen rather than one this code invented.
        width_px = max(1, self.map.widget.width())
        z_now = mv.zoom_for_resolution((xhi - xlo) / width_px)
        lon_min, lat_min = mv.meters_to_lonlat(xlo, ylo)
        lon_max, lat_max = mv.meters_to_lonlat(xhi, yhi)

        interior, info = ftl.has_interior(lat, lon)
        probes = [self._at_s(f * self.track.length)[:2]
                  for f in (0.0, 1.0 / 3.0, 2.0 / 3.0)]
        busy = QtWidgets.QProgressDialog(
            "Asking the imagery service how deep it goes here...",
            None, 0, 0, self)
        busy.setWindowTitle("Save map tiles")
        busy.setWindowModality(QtCore.Qt.WindowModal)
        busy.show()
        QtWidgets.QApplication.processEvents()
        try:
            z_max, detail = ftl.probe_max_zoom(probes, z_now)
        finally:
            busy.close()

        plan = ftl.plan_offline(lat, lon,
                                (lat_min, lat_max, lon_min, lon_max),
                                z_now, z_max, interior=interior)
        plan["view"] = (lat_min, lat_max, lon_min, lon_max)
        return plan, info, detail

    def save_tiles(self):
        """Download this venue's imagery for a weekend with no internet.

        Two layers, because a viewport at full depth is thousands of tiles of
        desert nobody will look at:

          * the whole CURRENT VIEW once, at the current zoom - the context you
            pan around in;
          * the tiles the centreline runs through and the ones inside the loop
            it makes, at EVERY zoom from the current one to the deepest the
            service has here - that is where anyone actually zooms in, to put
            a line on a kerb or see which side of an apex a trace went.

        The depth is probed, never assumed: above its last real level this
        service answers HTTP 200 with a flat grey square, and caching those is
        worse than the gap, because the map prefers the finest level ON DISK
        and a grey z21 tile then hides real z20 imagery underneath it. Three
        points along the lap are probed and the SHALLOWEST answer wins, so the
        depth is one the whole circuit has.

        If the centreline does not close on itself, or closes but encloses
        nothing worth the name - a point-to-point course, an out-and-back - the
        interior rule is dropped and only the ribbon gets the deep levels.
        """
        import time

        import fetch_tiles as ftl
        import mapview as mv

        if self.track is None:
            QtWidgets.QMessageBox.information(
                self, "No venue",
                "Select a venue first.\n\nWhich tiles are worth saving is "
                "decided by where the centreline runs and what it encloses, "
                "so there has to be one.")
            return
        if not mv.ALLOW_NETWORK:
            QtWidgets.QMessageBox.information(
                self, "Network is off",
                "TSL_DAQ_OFFLINE is set, so nothing can be downloaded.\n\n"
                "Unset it and try again - that switch exists to test this "
                "very case, a session with no connection.")
            return

        got = self._tile_plan(ftl, mv)
        if got is None:
            return
        plan, info, probe = got

        rows = ["zoom   tiles   of those deep   already have   to get"]
        for lv in plan["levels"]:
            have = lv["tiles"] - len(lv["missing"])
            rows.append(" z%-4d %6d   %13d   %12d   %6d"
                        % (lv["zoom"], lv["tiles"], lv["gated"], have,
                           len(lv["missing"])))
        shape = ("the centreline encloses %.0f m2 (compactness %.2f), so the "
                 "inside of the loop is included"
                 % (info["area_m2"], info["compactness"])
                 if plan["interior"] else
                 ("this centreline does not close on itself (%.0f m between "
                  "its ends), so only the ribbon it runs along gets the deep "
                  "levels" % info["gap_m"] if not info["closed"] else
                  "this centreline closes but encloses almost nothing "
                  "(compactness %.3f - an out-and-back, not a circuit), so "
                  "only the ribbon it runs along gets the deep levels"
                  % info["compactness"]))
        if not plan["missing"]:
            QtWidgets.QMessageBox.information(
                self, "Already cached",
                "Nothing to do - all %d tiles for %s are already on disk.\n\n"
                "%s"
                % (plan["tiles"], self.track.name, "\n".join(rows)))
            self._log("")
            self._log("MAP TILES for %s: all %d already cached"
                      % (self.track.name, plan["tiles"]))
            return

        ans = QtWidgets.QMessageBox.question(
            self, "Save map tiles",
            "Download %d tiles for %s - about %s?\n\n"
            "%s\n\n"
            "The view on screen is the plan: zoom %d covers all of it, and "
            "the whole track is inside it. Zooms %d to %d are only the deep "
            "tiles - %s.\n\n"
            "%s\n\n"
            "At roughly five tiles a second that is about %s. Tiles already "
            "on disk are skipped, so stopping and running it again later "
            "costs nothing."
            % (plan["missing"], self.track.name, self._size(plan["mb"]),
               "\n".join(rows),
               plan["z_now"], min(plan["z_now"] + 1, plan["z_max"]),
               plan["z_max"],
               "the deepest this service has imagery for along this track, "
               "probed just now" if plan["z_max"] > plan["z_now"] else
               "none - the current zoom is already as deep as the imagery "
               "goes here",
               shape,
               self._mmss(plan["missing"] / 5.0)),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.Yes)
        if ans != QtWidgets.QMessageBox.Yes:
            self._say("nothing downloaded")
            return

        todo = [t for lv in plan["levels"] for t in lv["missing"]]
        prog = QtWidgets.QProgressDialog(
            "Downloading %d tiles..." % len(todo), "Stop", 0, len(todo), self)
        prog.setWindowTitle("Save map tiles")
        prog.setWindowModality(QtCore.Qt.WindowModal)
        prog.setMinimumDuration(0)
        prog.setValue(0)
        ok = absent = failed = 0
        t0 = time.time()
        done = 0
        for i, (z, x, y) in enumerate(todo, 1):
            if prog.wasCanceled():
                break
            res = ftl.fetch(z, x, y)
            done = i
            if res == "ok":
                ok += 1
            elif res == "no-imagery":
                absent += 1
            elif res != "skip":
                failed += 1
            if i % 5 == 0 or i == len(todo):
                rate = i / max(0.01, time.time() - t0)
                prog.setLabelText(
                    "%d of %d tiles  -  %d downloaded, %d with no imagery, "
                    "%d failed\n%.1f a second, about %s left"
                    % (i, len(todo), ok, absent, failed, rate,
                       self._mmss((len(todo) - i) / max(0.2, rate))))
                prog.setValue(i)
                QtWidgets.QApplication.processEvents()
            # Politeness, not pacing: this is someone else's free tile
            # service, and one request at a time with a gap is gentler than
            # the two concurrent workers the live map already uses.
            time.sleep(0.05)
        stopped = prog.wasCanceled()
        prog.close()

        self.map.update_tiles()
        self._log("")
        self._log("MAP TILES for %s%s" % (self.track.name,
                                          " (STOPPED EARLY)" if stopped else ""))
        self._log("  plan: %d tiles over zoom %d-%d, %d were already on disk"
                  % (plan["tiles"], plan["z_now"], plan["z_max"],
                     plan["tiles"] - plan["missing"]))
        self._log("  %s" % shape)
        self._log("  probed depth: %s"
                  % ", ".join("%.4f,%.4f -> z%d" % p for p in probe))
        self._log("  fetched %d of %d: %d new, %d with no imagery at that "
                  "zoom, %d failed" % (done, len(todo), ok, absent, failed))
        self._log("  -> %s" % ftl.TILE_DIR)
        if absent:
            self._log("  the no-imagery ones are not a failure and will not")
            self._log("  be retried usefully - the service has nothing that")
            self._log("  deep here, and its grey placeholder is NOT cached")
        if failed or stopped:
            self._log("  run it again to pick up the rest; cached tiles are")
            self._log("  skipped, so it costs only what is still missing")
        self._say("map tiles: %d new, %d already had, %d failed"
                  % (ok, plan["tiles"] - plan["missing"], failed))

    @staticmethod
    def _mmss(seconds):
        seconds = max(0.0, float(seconds))
        if seconds < 10.0:
            return "a few seconds"
        if seconds < 90.0:
            return "%.0f seconds" % seconds
        return "%d min %02d s" % (int(seconds // 60), int(seconds % 60))

    @staticmethod
    def _size(mb):
        """kB below a megabyte. "about 0 MB" is not a download estimate."""
        return "%.0f kB" % (mb * 1024.0) if mb < 1.0 else "%.1f MB" % mb

    # ------------------------------------------------------------ upload

    def upload(self):
        est = self.estimator
        if est is None or not (getattr(est, "worker", None)
                               and est.worker.isRunning()):
            QtWidgets.QMessageBox.information(
                self, "Not connected",
                "Connect to the car on the Estimator Setup tab first.\n\n"
                "That tab owns the serial link; a second connection to the "
                "same radio would only fight with it.")
            return
        if self.track is None:
            QtWidgets.QMessageBox.information(
                self, "No centreline",
                "The car needs a centreline to project distance onto. Build or "
                "select one first.")
            return
        if not self.verify():
            if QtWidgets.QMessageBox.question(
                    self, "Verify failed",
                    "Verification found problems - see the report.\n\n"
                    "Upload anyway?") != QtWidgets.QMessageBox.Yes:
                return
        # The FULL name: the car replaces the venue of the same name, so a cut
        # one would add a second venue and leave the old line in force.
        name = self.name_edit.text().strip() or "uploaded"
        if len(name) > CAR_NAME_MAX or len(name.split()) > 1:
            QtWidgets.QMessageBox.warning(
                self, "Track name",
                "The car takes names of at most %d characters without spaces, "
                "and \"%s\" is not one.\n\nNothing was sent. Rename the track "
                "and save it first." % (CAR_NAME_MAX, name))
            return
        lines, n, spacing, half = upload_lines(
            name, self.track, self.line,
            [v for v in self.sectors if v > 0.0])
        est.send_lines(lines, "track %s: %d points at %.2f m, line %.2f deg"
                       % (name, n, spacing, self.line.heading))
        self._log("")
        self._log("sent %d lines: %d points at %.2f m, window %d points"
                  % (len(lines), n, spacing, half))
        self._log("  the car writes /TRACKS/<file> on its card, re-scans,")
        self._log("  and reads the file back to check the CRC it just wrote.")
        self._log("  It replies !TRK,OK,<name>,<points>,<slot>,<file>,")
        self._log("  <venues>,verified - and \"verified\" is the word that")
        self._log("  matters: the venue is on the card and survives a power")
        self._log("  cycle, because the card is the only place the car looks.")
        self._log("  Watch the Estimator Setup log.")
        self._log("")
        self._log("  This sent what is ON SCREEN. Save the venue and re-export")
        self._log("  gui/tracks/sd so the card and the master agree - that")
        self._log("  comparison is the only way to notice they have drifted.")
        self._say("uploading track %s (%d lines)" % (name, len(lines)), 10000)

    # ------------------------------------------------------------ drawing
    def _xy(self, lats, lons):
        lats = np.asarray(lats, float)
        lons = np.asarray(lons, float)
        good = np.isfinite(lats) & np.isfinite(lons)
        xs = np.full(len(lats), np.nan)
        ys = np.full(len(lats), np.nan)
        if good.any():
            xs[good], ys[good] = lonlat_to_meters_array(lons[good], lats[good])
        return xs, ys

    def _redraw(self):
        if self._updating:
            return
        self._updating = True
        try:
            self._draw()
        finally:
            self._updating = False

    def _draw(self):
        for it in self.labels:
            self.plot.removeItem(it)
        self.labels = []

        if self.lat is not None:
            xs, ys = self._xy(self.lat, self.lon)
            self.trace_item.setData(xs, ys, connect="finite")
        else:
            self.trace_item.setData([], [])

        if self.track is not None:
            cx, cy = self._xy(np.append(self.track.lat, self.track.lat[0]),
                              np.append(self.track.lon, self.track.lon[0]))
            self.centre_item.setData(cx, cy)
            self.sense_label.setText(
                "centreline runs %s seen from above (%d points, %.1f m)"
                % (rotation_sense(self.track.x, self.track.y),
                   len(self.track.x), self.track.length))
        else:
            self.centre_item.setData([], [])
            self.sense_label.setText("no centreline selected")

        # The line itself: a segment through the marker, perpendicular to the
        # direction of travel, as wide as the gate the firmware actually applies.
        hr = math.radians(self.line.heading)
        te, tn = -math.cos(hr), math.sin(hr)           # along the paint
        w = self.line.half_width
        p1 = offset_latlon(self.line.lat, self.line.lon, te * w, tn * w)
        p2 = offset_latlon(self.line.lat, self.line.lon, -te * w, -tn * w)
        lx, ly = self._xy([p1[0], p2[0]], [p1[1], p2[1]])
        self.sf_item.setData(lx, ly)

        tip = offset_latlon(self.line.lat, self.line.lon,
                            math.sin(hr) * DIR_HANDLE_M,
                            math.cos(hr) * DIR_HANDLE_M)
        ax, ay = self._xy([self.line.lat, tip[0]], [self.line.lon, tip[1]])
        self.dir_item.setData(ax, ay)
        self.arrow.setPos(ax[1], ay[1])
        # ArrowItem points along -angle with 0 = +x, and the tail should sit
        # back along the travel direction, so the head lands on the tip.
        self.arrow.setStyle(angle=180.0 - math.degrees(
            math.atan2(ay[1] - ay[0], ax[1] - ax[0])))

        self._place(self.h_sf, self.line.lat, self.line.lon)
        self._place(self.h_dir, tip[0], tip[1])
        self._place(self.h_wid, p1[0], p1[1])

        # Sectors: a tick across the centreline at each boundary.
        for i, item in enumerate(self.sec_items):
            h = self.h_sec[i]
            b = self.sectors[i] if i < len(self.sectors) else 0.0
            if self.track is None or b <= 0.0:
                item.setData([], [])
                h.setVisible(False)
                continue
            h.setVisible(True)
            la, lo, brg = self._at_s(b)
            n_e, n_n = -math.cos(math.radians(brg)), math.sin(math.radians(brg))
            q1 = offset_latlon(la, lo, n_e * 18.0, n_n * 18.0)
            q2 = offset_latlon(la, lo, -n_e * 18.0, -n_n * 18.0)
            sx, sy = self._xy([q1[0], q2[0]], [q1[1], q2[1]])
            item.setData(sx, sy)
            self._place(h, la, lo)
            tx, ty = self._xy([q1[0]], [q1[1]])
            lab = pg.TextItem("S%d  %.0f m" % (i + 1, b), color="#FFD60A",
                              anchor=(0, 1))
            lab.setPos(tx[0], ty[0])
            self.plot.addItem(lab, ignoreBounds=True)
            self.labels.append(lab)

        if self.cross:
            px, py = self._xy([c["lat"] for c in self.cross],
                              [c["lon"] for c in self.cross])
            self.cross_item.setData(px, py)
        else:
            self.cross_item.setData([], [])

        if not self._framed:
            src = None
            if self.track is not None:
                src = (self.track.lat, self.track.lon)
            elif self.lat is not None and np.isfinite(self.lat).any():
                src = (self.lat, self.lon)
            if src is not None:
                # Finite only. frame_track() takes min/max of what it is given
                # and a single NaN makes the whole range NaN, which pyqtgraph
                # refuses outright - and a log with no fix for a while is the
                # normal case, not an edge one.
                la = np.asarray(src[0], float)
                lo = np.asarray(src[1], float)
                keep = np.isfinite(la) & np.isfinite(lo)
                self.map.set_track(la[keep], lo[keep])
                self.map.frame_track()
                # set_track owns the trace curve on the live tab; here the trace
                # is drawn separately, so clear what it put down.
                self.map.track.setData([], [])
                self.map.marker.setData([], [])
                self._framed = True

    # --------------------------------------------------- editing the geometry
    def _cl_merc(self, ex, en):
        """The track's own ENU metres -> the map's web-mercator metres."""
        lat, lon = ft.to_geodetic(np.asarray(ex, float), np.asarray(en, float),
                                  self.track.lat0, self.track.lon0)
        return self._xy(lat, lon)

    def _cl_enu(self, mx, my):
        """The map's web-mercator metres -> the track's own ENU metres."""
        lon, lat = meters_to_lonlat(float(mx), float(my))
        x, y = self.track.enu([lat], [lon])
        return float(x[0]), float(y[0])

    def _cl_draw_toggle(self, on):
        """Start or abandon tracing a venue."""
        if on:
            self.b_cl.setChecked(False)      # one mode at a time
            where = self._cl_draw_where()
            if where is None:
                self.b_draw.setChecked(False)
                return
            self.cl_draw = []
            self.map.set_track(*where)
            self.map.frame_track()
            self.map.track.setData([], [])
            self.map.marker.setData([], [])
        else:
            self.cl_draw = None
        self.draw_box.setVisible(bool(on))
        for it in (self.draw_item, self.draw_dots, self.draw_curve):
            it.setVisible(bool(on))
        self._cl_draw_preview()
        self._redraw()

    def _cl_draw_where(self):
        """Somewhere to point the map, since a new venue has no geometry.

        The log's trace if one is open, else the start/finish line if it has
        been placed or typed in, else ask - because a blank map at zoom 2 is
        not somewhere a circuit can be traced.
        """
        if self.lat is not None and np.isfinite(self.lat).any():
            keep = np.isfinite(self.lat) & np.isfinite(self.lon)
            return (self.lat[keep], self.lon[keep])
        lat, lon = self.line.lat, self.line.lon
        if not (lat or lon):
            text, ok = QtWidgets.QInputDialog.getText(
                self, "Where is the venue?",
                "Latitude, longitude - anywhere on the circuit.\n\n"
                "There is no log open and no start/finish line placed, so "
                "there is nothing to centre the imagery on yet.")
            if not ok or not text.strip():
                return None
            try:
                parts = text.replace(",", " ").split()
                lat, lon = float(parts[0]), float(parts[1])
            except (ValueError, IndexError):
                self._say("could not read that as a latitude and longitude")
                return None
            self.line.lat, self.line.lon = lat, lon
            self._sync_fields()
        # A 1.5 km box, which frames a circuit without hunting for the zoom.
        half = 750.0
        a = offset_latlon(lat, lon, -half, -half)
        b = offset_latlon(lat, lon, half, half)
        return (np.array([a[0], b[0]]), np.array([a[1], b[1]]))

    def _cl_draw_preview(self):
        """The clicks, and the closed curve they imply."""
        pts = self.cl_draw
        if not pts:
            for it in (self.draw_item, self.draw_dots, self.draw_curve):
                it.setData([], [])
            self.draw_status.setText(
                "no points yet" if pts is not None else "")
            return
        lats = np.array([p[0] for p in pts])
        lons = np.array([p[1] for p in pts])
        dx, dy = self._xy(lats, lons)
        self.draw_dots.setData(dx, dy)
        if len(pts) >= 3:
            self.draw_item.setData(np.append(dx, dx[0]),
                                   np.append(dy, dy[0]))
            lat0, lon0 = float(lats.mean()), float(lons.mean())
            ex, en = ft.to_enu(lats, lons, lat0, lon0)
            sx, sy = ce.spline(ex, en, step=1.0)
            clat, clon = ft.to_geodetic(sx, sy, lat0, lon0)
            cx, cy = self._xy(np.append(clat, clat[0]),
                              np.append(clon, clon[0]))
            self.draw_curve.setData(cx, cy)
            seg = np.hypot(np.diff(np.append(sx, sx[0])),
                           np.diff(np.append(sy, sy[0])))
            self.draw_status.setText(
                "%d points, %.0f m round\nruns %s seen from above"
                % (len(pts), seg.sum(), rotation_sense(sx, sy)))
        else:
            self.draw_item.setData(dx, dy)
            self.draw_curve.setData([], [])
            self.draw_status.setText(
                "%d point%s - four closes a loop"
                % (len(pts), "" if len(pts) == 1 else "s"))

    def cl_draw_reverse(self):
        """Flip the direction of travel of the loop being traced."""
        if not self.cl_draw:
            return
        # Reversed, then rolled by one, so the point that was first stays
        # first: it is where s = 0 will land, and it should not move just
        # because the direction did. Same reasoning as
        # fetch_track.reverse_track().
        self.cl_draw = [self.cl_draw[0]] + list(reversed(self.cl_draw[1:]))
        self._cl_draw_preview()
        self._say("direction reversed")

    def cl_draw_finish(self):
        """Turn the traced loop into a centreline."""
        pts = self.cl_draw or []
        if len(pts) < 4:
            self._say("four points at least - a loop needs to close")
            return
        name = self.name_edit.text().strip()
        if not name or name == "new_track":
            self._say("give the venue a name in the Name box first")
            return
        if name in lt.Track.available():
            if QtWidgets.QMessageBox.question(
                    self, "That name is taken",
                    "There is already a track called %r.\n\nSaving would "
                    "write over its file, centreline and all. Carry on?"
                    % name) != QtWidgets.QMessageBox.Yes:
                return
        lats = np.array([p[0] for p in pts])
        lons = np.array([p[1] for p in pts])
        lat0, lon0 = float(lats.mean()), float(lons.mean())
        ex, en = ft.to_enu(lats, lons, lat0, lon0)
        sx, sy = ce.spline(ex, en, step=ce.DENSE_STEP_M)
        dlat, dlon = ft.to_geodetic(sx, sy, lat0, lon0)
        sf = (self.line.lat, self.line.lon) if (self.line.lat or
                                                self.line.lon) else (None, None)
        d = ce.drawn_track_data(name, dlat, dlon, len(pts), MAP_ATTRIBUTION,
                                sf_lat=sf[0], sf_lon=sf[1])
        self.track = lt.Track(d)
        L = self.track.length
        self.sectors = [round(L / 3.0, 1), round(2.0 * L / 3.0, 1)]

        self._log("")
        self._log("CENTRELINE TRACED: %s" % name)
        self._log("  %d points traced -> %d at %.2f m, %.1f m round"
                  % (len(pts), len(self.track.x), self.track.spacing, L))
        self._log("  runs %s seen from above - that IS the direction of "
                  "travel, and a card file has no flag to correct it"
                  % rotation_sense(self.track.x, self.track.y))
        approach = self.track.min_self_approach()
        self._log("  closest self-approach %.1f m -> projection window %.1f m"
                  % (approach, max(8.0, min(40.0, 0.4 * approach))))
        if approach < 15.0:
            # The window is the whole reason this number is printed: if it is
            # wider than half the self-approach, a noisy fix snaps onto the
            # wrong leg where the track doubles back and s jumps hundreds of
            # metres. A traced loop that crosses or nearly touches itself is
            # almost always a stray point, not a real hairpin.
            self._log("  WARNING: that is very close for a circuit - the loop "
                      "probably crosses itself or has a point out of order.")
            self._log("    Look for a point that jumps across the track, "
                      "remove it with Ctrl+click and click it in again.")
        self._log("  sectors set to thirds: %.1f m, %.1f m - move them where "
                  "they belong" % (self.sectors[0], self.sectors[1]))
        self._log("  traced over imagery, so it is an estimate, not a survey. "
                  "That is enough: lap deltas project both laps onto THIS "
                  "curve, so its error is common to both and cancels.")
        if not self.reanchor(quiet=True):
            self._log("  next: drag the start/finish line onto the curve, "
                      "with the bearing CARS CROSS IT - s = 0 follows it "
                      "there on its own")
        self._log("  NOT SAVED YET - press \"Save track\"")
        self._say("traced %s: %d points, %.0f m - place the start/finish line "
                  "next" % (name, len(self.track.x), L))
        self.b_draw.setChecked(False)      # leaves draw mode, clears cl_draw
        self._framed = False
        # NOT _fill_tracks(): the venue is not on disk yet, and refilling would
        # reset the combo to "(no track)" while a track is loaded. save_track()
        # refills it and selects the new name.
        self._sync_fields()
        self._redraw()
        # Straight into editing it, because a traced loop is a first pass and
        # refining it is the next thing anyone will want to do.
        self.b_cl.setChecked(True)

    def _cl_toggle(self, on):
        """Switch centreline editing on or off."""
        if on and self.track is None:
            self._say("select or build a centreline first - or trace one with "
                      "\"Draw centreline\"")
            self.b_cl.setChecked(False)
            return
        if on:
            self.b_draw.setChecked(False)
        self.cl_on = bool(on)
        self.cl_box.setVisible(self.cl_on)
        for it in (self.cl_item, self.cl_dots, self.cl_tan_item):
            it.setVisible(self.cl_on)
        if self.cl_on:
            self.cl_base = dict(self.track.data)
            self._cl_derive()
        else:
            self.cl_px = self.cl_py = self.cl_tx = self.cl_ty = None
            self.cl_base = None
            self._cl_sync_handles()
        self._redraw()

    def _cl_derive(self):
        """Control points from the current centreline, fitted to the tolerance.

        Reported, not assumed. The number that matters is how far the curve
        through these control points sits from the one on disk, because that
        is what turning edit mode on costs before anything is dragged.
        """
        trk = self.track
        tol = float(self.cl_tol.value())
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            idx, px, py, tx, ty, dmax, drms = ce.derive(trk, target_m=tol)
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.cl_px, self.cl_py = px, py
        # Seeded from the real curve, so the fit above holds. A point reverts
        # to the automatic estimate the moment it is dragged.
        self.cl_tx, self.cl_ty = tx.copy(), ty.copy()
        self._log("")
        self._log("centreline edit: %d control points, 1 per %.0f m"
                  % (len(px), trk.length / max(1, len(px))))
        self._log("  they reproduce the curve on disk to %.3f m worst, "
                  "%.3f m rms - that is what edit mode costs before you "
                  "touch anything" % (dmax, drms))
        if dmax > tol * 1.05:
            # Says which limit bound it. Asking for a tighter fit will not
            # help if the blocker is the minimum spacing between handles -
            # and a close pair is worse than a third of a metre of fit:
            # measured, it made a drag move the curve 2.6 m per metre.
            self._log("  that is wider than the %.2f m asked for: no handle "
                      "may sit within %.0f m of another along the lap, and "
                      "one stretch needs them closer than that to do better"
                      % (tol, ce.MIN_HANDLE_GAP_M))
        self._cl_preview(full=True)
        self._cl_sync_handles()

    def _cl_preview(self, full=False):
        """Redraw the edited curve, and measure it when asked.

        The measurement is the expensive half - a point-to-segment distance
        from every 1 m point of the original to the whole new curve - so it
        runs when a drag FINISHES, not on every mouse-move. Same reason
        _auto_anchor() waits for the mouse to come up.
        """
        if not self.cl_on or self.cl_px is None:
            self.cl_item.setData([], [])
            self.cl_dots.setData([], [])
            return
        # 1 m sampling for the screen; Apply uses the fine step.
        sx, sy = ce.spline(self.cl_px, self.cl_py, self.cl_tx, self.cl_ty,
                           step=1.0)
        mx, my = self._cl_merc(np.append(sx, sx[0]), np.append(sy, sy[0]))
        self.cl_item.setData(mx, my)
        dx, dy = self._cl_merc(self.cl_px, self.cl_py)
        self.cl_dots.setData(dx, dy)
        seg = np.hypot(np.diff(np.append(sx, sx[0])),
                       np.diff(np.append(sy, sy[0])))
        self.cl_len = float(seg.sum())
        if full:
            self.cl_dev = ce.deviation(self.track.x, self.track.y, sx, sy)[:2]
        self._cl_readout()

    def _cl_readout(self):
        if self.cl_px is None:
            self.cl_status.setText("")
            return
        gap = np.hypot(np.roll(self.cl_px, -1) - self.cl_px,
                       np.roll(self.cl_py, -1) - self.cl_py)
        fixed = int(np.sum(np.isfinite(self.cl_tx)))
        self.cl_status.setText(
            "%d handles, %d with a set tangent\n"
            "closest two %.1f m apart\n"
            "%.1f m round (%+.1f m)\n"
            "%.2f m from the saved curve at worst, %.2f m rms"
            % (len(self.cl_px), fixed, gap.min(), self.cl_len,
               self.cl_len - self.track.length, self.cl_dev[0],
               self.cl_dev[1]))

    def _cl_sync_handles(self):
        """Give a handle to each control point in view, and no others."""
        want = []
        if self.cl_on and self.cl_px is not None:
            (x0, x1), (y0, y1) = self.plot.vb.viewRange()
            mx, my = self._cl_merc(self.cl_px, self.cl_py)
            inside = np.where((mx >= x0) & (mx <= x1)
                              & (my >= y0) & (my <= y1))[0]
            if len(inside) <= CL_HANDLE_MAX:
                want = [(int(i), float(mx[i]), float(my[i])) for i in inside]
            else:
                self.cl_help.setText(
                    "%d control points in view - zoom in to get handles "
                    "(at most %d)" % (len(inside), CL_HANDLE_MAX))
        if want or not self.cl_on:
            self.cl_help.setText(
                "Drag a handle to move the curve.\n"
                "Shift+click the curve to add a handle.\n"
                "Ctrl+click a handle to remove it.")
        # Grow the pool to fit, then show exactly as many as are wanted. The
        # items are reused rather than recreated: adding and removing hundreds
        # of graphics items on every pan is what made the first attempt crawl.
        while len(self.cl_handles) < len(want):
            slot = len(self.cl_handles)
            h = pg.TargetItem(movable=True, size=11, symbol="o",
                              brush="#34C759", pen=pg.mkPen("k", width=1))
            h.sigPositionChanged.connect(
                lambda *_, k=slot: self._cl_drag(k))
            h.sigPositionChangeFinished.connect(
                lambda *_, k=slot: self._cl_drag(k, done=True))
            self.plot.addItem(h)
            self.cl_handles.append(h)
            t = pg.TargetItem(movable=True, size=9, symbol="t1",
                              brush="#FFD60A", pen=pg.mkPen("k", width=1))
            t.sigPositionChanged.connect(
                lambda *_, k=slot: self._cl_tan_drag(k))
            t.sigPositionChangeFinished.connect(
                lambda *_, k=slot: self._cl_tan_drag(k, done=True))
            self.plot.addItem(t)
            self.cl_tan_handles.append(t)
        self.cl_shown = [i for i, _x, _y in want]
        show_tan = self.cl_tan_show.isChecked()
        for slot, h in enumerate(self.cl_handles):
            t = self.cl_tan_handles[slot]
            if slot < len(want):
                _i, hx, hy = want[slot]
                h.blockSignals(True)
                h.setPos(pg.Point(hx, hy))
                h.blockSignals(False)
                h.setVisible(True)
                t.setVisible(show_tan)
            else:
                h.setVisible(False)
                t.setVisible(False)
        if show_tan:
            self._cl_place_tangents()
        else:
            self.cl_tan_item.setData([], [])

    def _cl_place_tangents(self):
        """Put each visible tangent handle out along its point's tangent."""
        if not self.cl_shown:
            self.cl_tan_item.setData([], [])
            return
        ax, ay = ce.effective_tangents(self.cl_px, self.cl_py,
                                       self.cl_tx, self.cl_ty)
        ex, en, lx, ly = [], [], [], []
        for slot, i in enumerate(self.cl_shown):
            tipx = self.cl_px[i] + ax[i] * ce.TANGENT_HANDLE_M
            tipy = self.cl_py[i] + ay[i] * ce.TANGENT_HANDLE_M
            ex.append(tipx)
            en.append(tipy)
            # The stalk, drawn both ways: a tangent is a direction through the
            # point, and showing only one side reads as an arrow.
            lx += [self.cl_px[i] - ax[i] * ce.TANGENT_HANDLE_M, tipx, np.nan]
            ly += [self.cl_py[i] - ay[i] * ce.TANGENT_HANDLE_M, tipy, np.nan]
        tx, ty = self._cl_merc(ex, en)
        for slot, i in enumerate(self.cl_shown):
            t = self.cl_tan_handles[slot]
            t.blockSignals(True)
            t.setPos(pg.Point(float(tx[slot]), float(ty[slot])))
            t.blockSignals(False)
        sx, sy = self._cl_merc(lx, ly)
        self.cl_tan_item.setData(sx, sy, connect="finite")

    def _cl_drag(self, slot, done=False):
        """A control point moved."""
        if self._updating or not self.cl_on or slot >= len(self.cl_shown):
            return
        i = self.cl_shown[slot]
        p = self.cl_handles[slot].pos()
        self.cl_px[i], self.cl_py[i] = self._cl_enu(p.x(), p.y())
        # The tangent travels WITH the point, rather than being handed back to
        # the automatic neighbour estimate. Releasing it was the first design
        # and it is measurably worse: the curve then moved up to 2.6 m per
        # metre of drag (scratchpad/cl_drag_gain.py), because the three-point
        # estimate can swing a long way when one neighbour is much nearer than
        # the other. Carrying the tangent makes a drag move the curve 1.00 m
        # per metre on every venue and every handle - which is the only thing
        # a drag should do. Changing the DIRECTION is what the tangent handle
        # is for, deliberately a separate gesture.
        self._cl_preview(full=done)
        if self.cl_tan_show.isChecked():
            self._cl_place_tangents()

    def _cl_tan_drag(self, slot, done=False):
        """A tangent handle moved: set that control point's tangent."""
        if self._updating or not self.cl_on or slot >= len(self.cl_shown):
            return
        i = self.cl_shown[slot]
        p = self.cl_tan_handles[slot].pos()
        ex, en = self._cl_enu(p.x(), p.y())
        dx, dy = ex - self.cl_px[i], en - self.cl_py[i]
        n = math.hypot(dx, dy)
        if n < 1.0:
            return
        # Stored per unit arc length, so a handle at exactly the drawn length
        # is a tangent of magnitude 1 - what a straight run of curve has.
        # Further out pulls the curve harder through the point.
        self.cl_tx[i] = dx / ce.TANGENT_HANDLE_M
        self.cl_ty[i] = dy / ce.TANGENT_HANDLE_M
        self._cl_preview(full=done)
        if done:
            self._cl_place_tangents()

    def _cl_click(self, ev):
        """Shift+click adds a point or handle; Ctrl+click removes the nearest.

        Drawing gets the click first: while a venue is being traced there are
        no control points to edit, and the two modes are mutually exclusive
        anyway.
        """
        mods = ev.modifiers()
        add = bool(mods & QtCore.Qt.ShiftModifier)
        rm = bool(mods & QtCore.Qt.ControlModifier)
        if not (add or rm):
            return                      # plain clicks still pan and zoom
        if self.cl_draw is not None:
            pos = self.plot.vb.mapSceneToView(ev.scenePos())
            lon, lat = meters_to_lonlat(float(pos.x()), float(pos.y()))
            ev.accept()
            if add:
                # In place, not at the end: see ce.nearest_span(). Appending
                # is right only while the loop is being laid down in order,
                # and wrong the moment a point is removed and clicked in
                # again - the loop then crosses itself.
                at = len(self.cl_draw)
                if len(self.cl_draw) >= 2:
                    lat0 = self.cl_draw[0][0]
                    lon0 = self.cl_draw[0][1]
                    ex, en = ft.to_enu([p[0] for p in self.cl_draw],
                                       [p[1] for p in self.cl_draw],
                                       lat0, lon0)
                    qx, qy = ft.to_enu([lat], [lon], lat0, lon0)
                    at = ce.nearest_span(ex, en, qx[0], qy[0])
                self.cl_draw.insert(at, (lat, lon))
            elif self.cl_draw:
                m_lat, m_lon = metres_per_degree(lat)
                d = [math.hypot((p[1] - lon) * m_lon, (p[0] - lat) * m_lat)
                     for p in self.cl_draw]
                k = int(np.argmin(d))
                if d[k] > 200.0:
                    self._say("no traced point near there")
                    return
                self.cl_draw.pop(k)
            self._cl_draw_preview()
            return
        if not self.cl_on or self.cl_px is None:
            return
        pos = self.plot.vb.mapSceneToView(ev.scenePos())
        ex, en = self._cl_enu(pos.x(), pos.y())
        ev.accept()
        if add:
            got = ce.insert(self.cl_px, self.cl_py, self.cl_tx, self.cl_ty,
                            ex, en)
            if got is None:
                self._say("there is already a handle within 3 m - drag that "
                          "one instead")
                return
            self.cl_px, self.cl_py, self.cl_tx, self.cl_ty, at = got
            self._say("handle added on the curve (%d now) - it has not moved "
                      "anything yet" % len(self.cl_px))
        else:
            d = np.hypot(self.cl_px - ex, self.cl_py - en)
            i = int(np.argmin(d))
            if d[i] > 25.0:
                self._say("no handle near there")
                return
            got = ce.delete(self.cl_px, self.cl_py, self.cl_tx, self.cl_ty, i)
            if got is None:
                self._say("that one cannot go: handle 0 is s = 0, the anchor "
                          "every reference lap is measured from")
                return
            self.cl_px, self.cl_py, self.cl_tx, self.cl_ty = got
            self._say("handle removed (%d left)" % len(self.cl_px))
        self._cl_preview(full=True)
        self._cl_sync_handles()

    def cl_revert(self):
        """Back to the geometry edit mode started from."""
        if not self.cl_on or self.cl_base is None:
            return
        self.track = lt.Track(self.cl_base, path=self.track.path)
        self._cl_derive()
        self._log("")
        self._log("centreline edit reverted")
        self._say("reverted to the saved centreline")
        self._redraw()

    def cl_apply(self):
        """Regenerate the 1 m centreline from the edited curve.

        Arc-length resampling through fetch_track.resample_closed(), the same
        function that spaced every other track in this project - so what comes
        out is the same kind of object as a fetched centreline and nothing
        downstream has to know it was touched by hand.
        """
        if not self.cl_on or self.cl_px is None:
            self._say("switch on \"Edit centreline\" first")
            return
        trk = self.track
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            x, y, L = ce.renormalise(self.cl_px, self.cl_py,
                                     self.cl_tx, self.cl_ty,
                                     spacing=trk.spacing)
            d_max, d_rms, at = ce.geometry_shift(trk, x, y)
            d = ce.track_data(trk, x, y, L, len(self.cl_px),
                              tol=float(self.cl_tol.value()))
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        was_len, was_n = trk.length, len(trk.x)
        was_s = float(trk.s[at]) if at < len(trk.s) else 0.0
        self.track = lt.Track(d, path=trk.path)
        self.track.start_finish = trk.start_finish

        self._log("")
        self._log("CENTRELINE APPLIED from %d control points"
                  % len(self.cl_px))
        self._log("  %d points -> %d at %.2f m, %.2f m -> %.2f m round "
                  "(%+.2f m)" % (was_n, len(x), self.track.spacing, was_len,
                                 self.track.length, self.track.length - was_len))
        self._log("  moved %.2f m at worst (at s = %.0f m), %.2f m rms"
                  % (d_max, was_s, d_rms))
        self._log("  closest self-approach %.1f m -> projection window %.1f m"
                  % (self.track.min_self_approach(),
                     max(8.0, min(40.0, 0.4 * self.track.min_self_approach()))))
        if not self.reanchor(quiet=True):
            self._log("  s = 0 NOT re-anchored: the line does not cross this "
                      "curve - drag it onto the curve and s = 0 will follow")
        # The cost nobody can see from the map. Reference laps are indexed by
        # distance along THIS curve; moving it under them re-points every
        # sample, and analysis.anchor_moved_m() cannot report it because s = 0
        # may not have moved at all.
        refs = self._cl_refs_for_track()
        if refs and d_max > 0.5:
            self._log("  %d reference lap(s) for this venue are indexed "
                      "against the OLD curve: %s" % (len(refs),
                                                     ", ".join(refs)))
            self._log("    re-cut them from their logs. The anchor check in "
                      "Lap Analysis will NOT flag this - s = 0 has not moved, "
                      "the curve under it has.")
        if self.sectors and any(v > 0 for v in self.sectors):
            self._log("  sectors kept at %s - they are distances, so they now "
                      "sit on slightly different geometry"
                      % ", ".join("%.1f m" % v for v in self.sectors if v > 0))
        self._log("  NOT SAVED YET - press \"Save track\"")
        self._say("centreline regenerated at %.2f m spacing; save to keep it"
                  % self.track.spacing)
        self.cl_base = dict(self.track.data)
        self._cl_derive()
        self._sync_fields()
        self._redraw()

    def _cl_refs_for_track(self):
        """Names of the saved reference laps that belong to this venue."""
        out = []
        try:
            import json
            # list_names() returns {name: path}, the writable root winning.
            for name, p in sorted(
                    paths.list_names("reference_laps", ".json").items()):
                try:
                    with open(p) as fh:
                        if json.load(fh).get("track") == self.track.name:
                            out.append(name[:-5])
                except (OSError, ValueError):
                    continue
        except OSError:
            pass
        return out

    def _at_s(self, s_m):
        """(lat, lon, bearing) at a distance into the lap."""
        trk = self.track
        i = int(round((s_m % trk.length) / trk.spacing)) % len(trk.x)
        j = (i + max(1, int(round(5.0 / trk.spacing)))) % len(trk.x)
        brg = math.degrees(math.atan2(trk.x[j] - trk.x[i],
                                      trk.y[j] - trk.y[i])) % 360.0
        return float(trk.lat[i]), float(trk.lon[i]), brg

    def _place(self, handle, lat, lon):
        x, y = lonlat_to_meters(lon, lat)
        handle.blockSignals(True)
        handle.setPos(pg.Point(x, y))
        handle.blockSignals(False)

    # ------------------------------------------------------------ interaction
    def _drag(self, which):
        """A handle moved. Translate it back into the model, then redraw."""
        if self._updating:
            return
        h = {"sf": self.h_sf, "dir": self.h_dir, "wid": self.h_wid,
             "s0": self.h_sec[0], "s1": self.h_sec[1]}[which]
        p = h.pos()
        lon, lat = meters_to_lonlat(float(p.x()), float(p.y()))
        if which == "sf":
            self.line.lat, self.line.lon = lat, lon
        elif which in ("dir", "wid"):
            m_lat, m_lon = metres_per_degree(self.line.lat)
            de = (lon - self.line.lon) * m_lon
            dn = (lat - self.line.lat) * m_lat
            if which == "dir":
                if math.hypot(de, dn) < 1.0:
                    return
                self.line.heading = math.degrees(math.atan2(de, dn)) % 360.0
            else:
                # Only the component ACROSS the direction of travel counts: the
                # half-width gates |lateral|, so dragging the handle up the
                # straight must not widen the line.
                hr = math.radians(self.line.heading)
                lat_m = abs(-de * math.cos(hr) + dn * math.sin(hr))
                self.line.half_width = float(min(200.0, max(2.0, lat_m)))
        else:
            if self.track is None:
                return
            i = int(which[1])
            x, y = self.track.enu([lat], [lon])
            k = int(np.argmin((self.track.x - x[0]) ** 2
                              + (self.track.y - y[0]) ** 2))
            self.sectors[i] = float(self.track.s[k])
        self._sync_fields()
        self._redraw()

    def _sync_fields(self):
        """Model -> spin boxes, without the boxes writing back as we go."""
        was = self._updating
        self._updating = True
        try:
            self.lat_edit.setValue(self.line.lat)
            self.lon_edit.setValue(self.line.lon)
            self.hdg_edit.setValue(self.line.heading)
            self.wid_edit.setValue(self.line.half_width)
            L = self.track.length if self.track is not None else 20000.0
            for i, sb in enumerate(self.sec_edit):
                sb.setRange(0.0, L)
                sb.setValue(self.sectors[i] if i < len(self.sectors) else 0.0)
        finally:
            self._updating = was

    def _fields_changed(self):
        if self._updating:
            return
        moved = (self.line.lat != self.lat_edit.value()
                 or self.line.lon != self.lon_edit.value()
                 or self.line.heading != self.hdg_edit.value() % 360.0
                 or self.line.half_width != self.wid_edit.value())
        self.line.lat = self.lat_edit.value()
        self.line.lon = self.lon_edit.value()
        self.line.heading = self.hdg_edit.value() % 360.0
        self.line.half_width = self.wid_edit.value()
        self.sectors = [sb.value() for sb in self.sec_edit]
        self._redraw()
        # Typing a position is the same act as dragging one, so it gets the
        # same follow-up. Guarded on the line actually having moved, or editing
        # a sector box would re-anchor for no reason.
        if moved:
            self._auto_anchor()
