# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Live telemetry plotter for the tsl_daq CSV stream.

Reads the '$'-prefixed comma-separated telemetry lines the firmware emits and
plots any numeric channel against time. Non-telemetry lines (boot messages,
command replies) are ignored, so it is safe to point at a port carrying mixed
traffic.

Serial reading runs on its own thread and hands rows to the UI through a Qt
signal; the plot redraws on a timer rather than per-sample, so a fast stream
can't outrun the GUI.

Run:  python telemetry_gui.py
"""

import json
import os
import queue
import re
import struct
import sys
import time

import numpy as np
import pyqtgraph as pg
import serial

import serialport
import serial.tools.list_ports
import xbee_config
from PySide6 import QtCore, QtGui, QtWidgets

import laptiming as lt
import paths
import units as un
from mapview import MapView

# Field layout of the firmware's telemetry line. Index 0 is the '$'-prefixed
# GPS date, which is why it is skipped. Names match the .ino variables.
FIELDS = [
    ("gpsDate", "text"),
    ("gpsTime", "float"),      # NMEA HHMMSS.mmm as a number, not seconds
    ("imuSampleUtc", "float"),  # -1 until the PPS clock anchors
    ("uptime", "float"),        # seconds since boot - the natural X axis
    ("latitude", "nmea"),       # DDMM.mmmm + N/S
    ("longitude", "nmea"),      # DDDMM.mmmm + E/W
    ("altitude", "float"),
    ("speedMph", "float"),
    ("heading", "float"),
    ("accelX", "float"),
    ("accelY", "float"),
    ("accelZ", "float"),
    ("gyroX", "float"),
    ("gyroY", "float"),
    ("gyroZ", "float"),
    ("magX", "float"),
    ("magY", "float"),
    ("magZ", "float"),
    ("encoder", "float"),
    # motorRPM was removed 2026-10-02: it belonged to a different
    # project and never measured anything on this car. Older logs
    # still contain the column, so they now mis-align by one field
    # from "encoder" onwards - see sample_logs for pre-2026-10-02 files.
    ("analogIn", "float"),
    ("fixQual", "float"),      # 0 = no fix; added 2026-10-01
    ("numSats", "float"),
    ("seq", "float"),         # frame counter; gap detection
    # --- the car's own fused estimate, appended 2026-10-06 ---
    # Named differently from the PC estimator's fused_* channels on purpose
    # (fusedAccLong here, fused_accelLong there) so both can be plotted
    # together: the whole point is to see where the 6-state filter running on
    # the Due disagrees with the 24-state one running in post.
    #
    # Note fusedLat/fusedLon are PLAIN DECIMAL DEGREES - "float", not "nmea" -
    # unlike the raw latitude/longitude columns beside them.
    ("fusedLat", "float"),
    ("fusedLon", "float"),
    ("fusedAlt", "float"),
    ("fusedSpeed", "float"),
    ("fusedAccLong", "float"),    # m/s^2, body +X, forward positive
    ("fusedAccLat", "float"),     # m/s^2, body +Y, LEFT positive
    ("fusedRollRate", "float"),   # deg/s about +X
    ("fusedPitchRate", "float"),  # deg/s about +Y, nose-down positive
    ("fusedYawRate", "float"),    # deg/s about +Z, left-turn positive
    # --- the car's own lap timing, appended 2026-10-06 ---
    # These were radio-only until now, which meant the live tab could plot
    # against the distance axis the car actually used while Lap Analysis had to
    # re-derive one. Logging them lets post-session analysis line up with what
    # the driver saw at the time.
    #
    # lapTrack is -1 when the car has not identified a venue; the binary
    # channel uses 255 for the same thing, because it is unsigned there.
    ("lapCount", "float"),
    ("lapTrack", "float"),
    ("lapDist", "float"),         # m, integrated FUSED speed - see lapEngine
    ("lapElapsed", "float"),      # s into the current lap
    ("lapDeltaBest", "float"),    # s, + is slower than the reference
    ("lapPredicted", "float"),    # s, projected finish if the pace holds
    ("lapBest", "float"),         # s, the reference lap's time
]

# The SD log's text columns and the radio's binary channels carry the SAME four
# lap quantities under different names. The binary names are the ones the live
# tab, the HUD and the analysis use, so a row read from a text line is renamed
# to them in parse_line() and the channel list shows each quantity once.
# (lapCount, lapDist and lapElapsed already share a name in both formats.)
LEGACY_NAMES = {"lapTrack": "trackId", "lapDeltaBest": "deltaBest",
                "lapPredicted": "predictedLap", "lapBest": "bestLap"}


def _unique(names):
    """`names` without repeats, order kept."""
    return list(dict.fromkeys(names))


# Everything through analogIn is the original format; later additions are
# optional. See parse_line().
REQUIRED_FIELDS = [n for n, _k in FIELDS].index("analogIn") + 1

X_FIELD = "uptime"

# Pit lane limit offered by default. Circuits differ, so this is only a
# starting point - the car clamps anything above 99 to fit a uint8_t.
DEFAULT_PIT_SPEED_MPH = 35
# The car repeats !GPS,0 every 5 s while its GPS receiver is silent; three
# missed repeats and the warning is dropped.
GPS_SILENT_HOLD_S = 16.0

# The car's telemetry tick. Every tick is logged to its SD card; the radio
# sends every Nth (the stride, carried in each frame's flags), so the live
# rate is CAR_TICK_HZ / stride and sequence numbers step by the stride.
CAR_TICK_HZ = 40.0
# Radio rates the car accepts with "RATE <hz>". 10 is its boot default.
RADIO_RATES_HZ = (40, 20, 10, 5)
DEFAULT_RADIO_HZ = 10

# Reconnect backfill limits.
#
# The car replays a gap from its SD log as binary frames at the live stride.
# Measured on the bench (2026-12-21): ~92 frames/s from the SD card at the
# car's 7000 B/s budget - so at 10 Hz a second of link recovers ~9 s of
# driving (the old ASCII replay managed 0.25 s). A gap in the last ~20 s comes
# from the car's RAM instead: ~78 frames/s. Ten minutes offline is about a
# minute to fetch; beyond that, skip and say so.
RESUME_MAX_BACKFILL_S = 600.0
# Tolerance before a falling sequence number is read as a car restart rather
# than ordinary out-of-order arrival.
RESUME_REBOOT_SLACK = 100

# Channels the car computes itself and sends over the binary link only. They are
# not in FIELDS because the ASCII CSV line does not carry them, and the names
# must match the firmware's BIN_CHANNELS table exactly - that is what the
# schema binds them by.
#
# The car-health ids (23..30) are deliberately absent: they are declared in the
# firmware so the ids never shift, but nothing is wired to them yet, and eight
# flat-zero traces in the channel list would be noise.
CAR_FIELDS = [
    ("lapCount",     ""),
    ("trackId",      ""),
    ("lapDist",      "m"),
    ("lapElapsed",   "s"),
    ("deltaBest",    "s"),
    ("predictedLap", "s"),
    ("bestLap",      "s"),
    ("pitSpeed",     "mph"),
    # --- binary channel ids 47-50, added 2026-11-10 -----------------------
    # Not the car's: these come from Z:\Programming\Arduino\tsl_daq_model_rocket,
    # whose ground station appends them past the car's highest id (46) exactly
    # as the firmware's own BIN_CHANNELS comment requires. rssi and snr are
    # measured by the RECEIVING radio, which is why the car has no equivalent -
    # link quality is not something its wired link varies.
    #
    # The car never sends them, so in a car session they stay NaN and plot as
    # nothing, exactly like any channel a device does not have. The cost of
    # having them here is four more entries in the channel list; the benefit is
    # that a rocket flight is read by this GUI with no fork of it.
    #
    # vbat is the one that earns its place: a 400 mAh flight pack browning out
    # mid-flight and a pack that was simply flat look identical in the logs
    # without it.
    ("rssi",         "dBm"),
    ("snr",          "dB"),
    ("hdop",         ""),
    ("vbat",         "V"),
]
MAX_POINTS = 20000          # ~8 minutes at 40Hz
CAPACITY = MAX_POINTS * 2   # headroom so trimming is rare (see _on_row)
PLOT_INTERVAL_MS = 100      # redraw at 10fps regardless of sample rate; the
                            # paint cost of several stacked plots dominates,
                            # and telemetry reads fine at this rate
DEFAULT_WINDOW_S = 200      # visible time span when following the live edge
USE_GPU = "--no-gpu" not in sys.argv   # OpenGL viewport; --no-gpu forces raster

# A colourblind-safe qualitative palette, so overlaid traces stay separable.
PALETTE = [
    "#4C78A8", "#F58518", "#54A24B", "#E45756", "#72B7B2",
    "#EECA3B", "#B279A2", "#FF9DA6", "#9D755D", "#BAB0AC",
]


def format_lap(seconds):
    """m:ss.mmm for a lap time, or a dash."""
    if seconds is None:
        return "--"
    m = int(seconds // 60)
    s_ = seconds - 60 * m
    return ("%d:%06.3f" % (m, s_)) if m else ("%.3f" % s_)


def nmea_to_degrees(token: str):
    """DDMM.mmmm + hemisphere letter -> signed decimal degrees.

    Degrees are whatever precedes the last two whole-number digits, so
    integer-dividing by 100 handles both the 2-digit latitude and 3-digit
    longitude forms.
    """
    token = token.strip()
    if not token:
        return None
    hemi = ""
    if token[-1] in "NSEW":
        hemi = token[-1]
        token = token[:-1]
    if not token:
        return None
    try:
        raw = float(token)
    except ValueError:
        return None
    deg = int(raw / 100.0)
    value = deg + (raw - deg * 100.0) / 60.0
    if hemi in ("S", "W"):
        value = -value
    return value


def _crc16_table():
    """The 256 CRCs of a single byte, which is all a byte-wise CRC needs."""
    out = []
    for b in range(256):
        crc = b << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000
                   else (crc << 1) & 0xFFFF)
        out.append(crc)
    return tuple(out)


_CRC16 = _crc16_table()


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE, matching crc16() in the firmware.

    BYTE-WISE, off a 256-entry table. The bit loop this replaces was 87% of
    the time spent reading a log - 2.661 s of 3.071 s on the round2 log, and
    16.5 s of frozen GUI for TLM019 - because it ran eight Python iterations
    per character of a ~240 character line, 1920 per row.

    The table is generated from that same bit loop at import, so there are not
    two expressions of the polynomial to keep in step; and the two were checked
    against each other on all 256 single bytes, 4000 random strings and the
    646,432 real telemetry lines in sample_logs before this replaced it.
    """
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC16[(crc >> 8) ^ b]
    return crc


# A column name the schema does not know. It is plotted and nothing else:
# see log_columns() for why, and filters.apply_filters(generic=...) for the
# stages it must not pass through.
GENERIC = "generic"

_IDENT = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_KNOWN = {name: kind for name, kind in FIELDS}


def header_columns(path, limit=60):
    """Column names from a header line above the data, or None.

    The car's own logs have no header - every line starts with '$' and the
    columns ARE FIELDS, positionally. But a device that writes this format and
    has channels the car does not must say so somewhere, and
    tsl_daq_model_rocket's ground station names every column in a '#' comment
    block:

        # gpsDate,gpsTime,...,lapBest,rssi,snr,hdop,vbat,mode

    So: scan the lines above the first '$' record and take the last one that
    looks like a column list - four or more bare identifiers, two of which
    FIELDS knows. The prose in the same comment block has commas in it
    ("...FIELDS in order," / "DDMM.mmmm+hemisphere, as parse_line expects")
    and fails the identifier test on every token, which is what keeps this from
    reading a sentence as a schema.

    Cheap: it stops at the first record, so it reads a few hundred bytes of a
    33 MB log.
    """
    best = None
    try:
        with open(path, "rb") as fh:
            for n, raw in enumerate(fh):
                if n >= limit or raw[:1] == b"$":
                    break
                line = raw.decode("utf-8", "replace").strip()
                if line.startswith("#"):
                    line = line.lstrip("#").strip()
                if not line:
                    continue
                names = [p.strip() for p in line.split(",")]
                if len(names) < 4:
                    continue
                if not all(_IDENT.match(p) for p in names):
                    continue
                if sum(1 for p in names if p in _KNOWN) < 2:
                    continue
                best = names
    except OSError:
        return None
    return best


def log_columns(path):
    """[(name, kind)] for `path`: its header's columns, or FIELDS.

    A header name FIELDS knows keeps its kind, which matters more than it
    looks: `latitude` is "nmea" (DDMM.mmmm+hemisphere, not degrees) and
    `gpsDate` is "text", and a header cannot say either. Everything else is
    GENERIC - a plain float column the schema has never heard of.

    Duplicates are dropped rather than merged, keeping the first position: two
    columns of the same name is a broken header, and silently taking the second
    would plot the wrong one.
    """
    names = header_columns(path)
    if not names:
        return list(FIELDS)
    out, seen = [], set()
    for name in names:
        if name in seen:
            out.append((None, "text"))      # a placeholder, so later columns
            continue                        # keep their positions
        seen.add(name)
        out.append((name, _KNOWN.get(name, GENERIC)))
    return out


def parse_line(line: str, require_crc: bool = False, columns=None):
    """Return {name: float} for a telemetry line, or None if it isn't one.

    Lines may carry an NMEA-style "*XXXX" CRC trailer. When present it is
    verified and a mismatch rejects the line outright - a corrupted frame that
    still parses is worse than a missing one, because it gets plotted. Logs
    recorded before the trailer existed simply have none, so it stays optional.

    `columns` overrides FIELDS with a layout read from the file's own header -
    see log_columns(). Without it the positional FIELDS layout applies, which
    is what the live radio feed and the car's own logs need.
    """
    if not line.startswith("$"):
        return None
    star = line.rfind("*")
    crc_ok = None
    if star > 0 and len(line) - star == 5:
        try:
            want = int(line[star + 1:], 16)
        except ValueError:
            want = None
        if want is not None:
            crc_ok = crc16(line[1:star].encode("ascii", "replace")) == want
            if not crc_ok:
                return None
            line = line[:star]
    if require_crc and crc_ok is None:
        return None
    parts = line[1:].split(",")
    layout = FIELDS if columns is None else columns
    # Only the original columns are required. Fields appended later (fixQual,
    # numSats) are optional, so logs recorded before they existed still parse -
    # requiring the full list silently rejected every older file outright.
    #
    # A file with its own header is held to ITS width, not the car's: a device
    # that writes fewer columns and says so is not a truncated car log.
    if len(parts) < min(REQUIRED_FIELDS, len(layout)):
        return None

    row = {}
    for idx, (name, kind) in enumerate(layout):
        if idx >= len(parts):
            break
        raw = parts[idx].strip()
        if kind == "text" or name is None:
            continue
        name = LEGACY_NAMES.get(name, name)
        if kind == "nmea":
            value = nmea_to_degrees(raw)
        else:
            try:
                value = float(raw)
            except ValueError:
                value = None
        if value is not None:
            row[name] = value
    return row or None


def read_log(path, progress=None, fields=None, columns=None):
    """Parse a '$' telemetry log. The one reader every tab uses.

    Returns a list of row dicts - or, with `fields`, a dict of lists holding
    just those channels. A caller that wants four columns out of forty should
    say so: the row dicts for a 33 MB log are hundreds of megabytes, and the
    only good reason to keep them is to display them.

    `progress(bytes_done, bytes_total, rows_so_far)` is called every few
    thousand lines and may return False to cancel, in which case this returns
    None - distinct from [] for a file with no telemetry in it.

    PROGRESS IS BY BYTES, not by records. How many records a file holds is not
    known until it has been read, which is the very thing being waited for, and
    a bar that cannot say how far through it is may as well be a spinner.

    Read as BINARY and decoded per line, which makes the byte count exact
    rather than an estimate from a text stream's opaque tell().

    `columns` is the layout from log_columns(); it is read from the file when
    not supplied, so every caller picks up a device's extra channels without
    asking for them. Pass it explicitly when the names are wanted too - which
    is what the Lap Analysis tab does, to build its channel list.
    """
    if columns is None:
        columns = log_columns(path)
    total = max(1, os.path.getsize(path))
    rows = [] if fields is None else None
    cols = None if fields is None else {k: [] for k in fields}
    done = kept = lines = 0
    with open(path, "rb") as fh:
        for raw in fh:
            done += len(raw)
            lines += 1
            if raw[:1] == b"$":
                row = parse_line(raw.decode("utf-8", "replace").strip(),
                                 columns=columns)
                if row:
                    kept += 1
                    if cols is None:
                        rows.append(row)
                    else:
                        for name, col in cols.items():
                            col.append(row.get(name, float("nan")))
            if progress is not None and not lines & 2047:
                if progress(done, total, kept) is False:
                    return None
    if progress is not None:
        progress(total, total, kept)
    return rows if cols is None else cols


def load_log(parent, path, fields=None, columns=None, reader=None):
    """read_log() behind a progress dialog. None if the user cancelled.

    `reader(path, progress=...)` replaces read_log for another kind of file.

    The dialog has a 400 ms minimum duration, so a small log opens with no
    flicker at all and only a long one puts anything on screen - which is the
    difference between a progress bar and an interruption.
    """
    name = os.path.basename(path)
    total = max(1, os.path.getsize(path))
    dlg = QtWidgets.QProgressDialog("Reading %s..." % name, "Cancel",
                                    0, 1000, parent)
    dlg.setWindowTitle("Open log")
    dlg.setWindowModality(QtCore.Qt.WindowModal)
    dlg.setMinimumDuration(400)
    dlg.setAutoClose(False)
    dlg.setAutoReset(False)
    dlg.setValue(0)

    def tick(done, size, rows):
        if dlg.wasCanceled():
            return False
        dlg.setValue(int(1000.0 * done / size))
        dlg.setLabelText("%s\n%.1f of %.1f MB, %s records"
                         % (name, done / 1048576.0, size / 1048576.0,
                            format(rows, ",")))
        QtWidgets.QApplication.processEvents()
        return True

    try:
        if reader is not None:
            return reader(path, progress=tick)
        return read_log(path, progress=tick, fields=fields,
                        columns=columns)
    finally:
        dlg.close()


# ---------------------------------------------------------------- binary ----
BIN_SYNC = b"\xA5\x5A"
BIN_FLAG_REPLAY = 0x01
BIN_FLAG_KEY = 0x02
BIN_STRIDE_SHIFT = 4        # flags high nibble: radio stride - 1
_CT_WIDTH = {0: 1, 1: 2, 2: 2, 3: 4, 4: 4}
_CT_SIGNED = {1, 3}


class BinaryDecoder:
    """Decodes the car's on-change binary frames into complete rows.

    Two things make this more than a struct.unpack. First the schema is fetched
    from the car rather than hardcoded, so adding a channel to the firmware does
    not require a matching edit here - with a channel list that is about to grow
    into engine and fuel data, a stale local copy would silently mis-scale.

    Second, frames only carry channels that CHANGED, so a frame on its own is
    not a sample. State is carried forward and a complete row is emitted every
    frame, which is what the plots and the analysis path already expect.
    """

    def __init__(self):
        self.channels = []          # [{id, name, type, scale}]
        self.state = {}
        self.have_schema = False
        self.crc_rejects = 0
        # Channel ids the car sends on the radio (!RADIOMASK in the schema).
        # None means the car did not say, i.e. firmware that sends them all.
        self.radio_mask = None

    def set_schema(self, channels, radio_mask=None):
        self.channels = channels
        self.radio_mask = radio_mask
        self.have_schema = True

    def decode(self, body):
        """body = length byte .. last payload byte (CRC already checked)."""
        if not self.have_schema or len(body) < 18:
            return None
        flags = body[1]
        replay = bool(flags & BIN_FLAG_REPLAY)
        # A replayed frame is self-contained and OLD, so it is decoded on its
        # own. Folding it into the live state would leave its stale values in
        # every live row after it until those channels next changed.
        state = {} if replay else self.state
        # 64-bit channel bitmap. It was 32 until the lap-timing channels took
        # the count past 31; the firmware writes it as two little-endian u32s.
        seq, uptime_ms, bitmap = struct.unpack_from("<IIQ", body, 2)
        off = 18
        for c in self.channels:
            if not (bitmap & (1 << c["id"])):
                continue
            w = _CT_WIDTH.get(c["type"], 4)
            if off + w > len(body):
                return None                   # truncated: reject the frame
            raw = int.from_bytes(body[off:off + w], "little",
                                 signed=c["type"] in _CT_SIGNED)
            off += w
            state[c["name"]] = raw / c["scale"] if c["scale"] != 1.0 else float(raw)
        row = dict(state)
        row["seq"] = float(seq)
        row["uptime"] = uptime_ms / 1000.0
        row["_replay"] = replay
        row["_stride"] = ((flags >> BIN_STRIDE_SHIFT) & 0x0F) + 1
        return row


def parse_schema_line(line, into):
    """Collect '!CH,id,name,type,scale,unit' lines into a channel list."""
    if not line.startswith("!CH,"):
        return False
    f = line.split(",")
    if len(f) < 5:
        return False
    try:
        into.append({"id": int(f[1]), "name": f[2], "type": int(f[3]),
                     "scale": float(f[4]), "unit": f[5] if len(f) > 5 else ""})
    except ValueError:
        return False
    return True


class SerialReader(QtCore.QThread):
    """Reads lines off the port and emits parsed rows."""

    row_ready = QtCore.Signal(dict)
    backfill_row = QtCore.Signal(dict)   # replayed frame, out of order by design
    status = QtCore.Signal(str)
    notice = QtCore.Signal(str)      # non-CSV lines: boot messages, !ACK replies
    # True once the port is open, False if opening failed. The port is opened
    # inside run(), on the reader's own thread, so the caller cannot know
    # synchronously whether it worked - and connect_to() used to return True
    # regardless, which left the UI reporting "streaming" with nothing
    # connected at all.
    opened = QtCore.Signal(bool)
    # {channel name: sent on the radio?} once a schema arrives.
    radio_channels = QtCore.Signal(dict)

    def __init__(self, port, baud, parent=None, resume_seq=None):
        super().__init__(parent)
        self._port = port
        self._baud = baud
        self._running = False
        self._tx = queue.Queue()     # commands wait here for the reader thread
        self.lines_seen = 0
        self.parse_failures = 0
        self.crc_failures = 0
        # Link bookkeeping. `gaps` holds (first_missing, last_missing) pairs,
        # which is what a backfill request is made of.
        #
        # `resume_seq` carries the last sequence number seen by a PREVIOUS
        # connection, so a disconnect/reconnect is detected as a gap like any
        # other. Without it the first frame after reconnecting simply became a
        # new baseline and the missing stretch was never noticed - backfill only
        # ever covered dropouts that happened while the link stayed open.
        self.last_seq = resume_seq
        # (first, last, stride): only multiples of the stride in first..last
        # were ever sent, so only those are missing.
        self.gaps = []
        self.frames_missed = 0
        self.stride = 1              # the live stream's, from its frames
        self.decoder = BinaryDecoder()
        self._schema_tmp = []
        self._schema_mask = None
        self._in_schema = False
        self._text = bytearray()     # ASCII interleaved between binary frames

    def send(self, text):
        """Queue a command for transmission. Safe to call from the GUI thread.

        The port belongs to this thread, so writing to it directly from the GUI
        would race the reader. Queueing keeps all port access on one thread.
        """
        self._tx.put(text)

    def run(self):
        self._running = True
        try:
            # open_port, not serial.Serial: the frames are binary and
            # CRC-checked, so a port that rewrites a byte shows up as
            # CRC failures that look exactly like a weak RF link.
            ser = serialport.open_port(self._port, self._baud,
                                       timeout=0.2)
        except serial.SerialException as exc:
            self.status.emit(f"Could not open {self._port}: {exc}")
            self.opened.emit(False)
            return

        self.opened.emit(True)
        self.status.emit(f"Connected to {self._port} @ {self._baud}")
        # Ask for the channel table straight away; frames cannot be decoded
        # until it arrives. RETRIED, because a single request is not reliable:
        # the car can be busy at connect time - enumerating a card with dozens
        # of large files takes seconds - and a missed reply leaves the decoder
        # with no schema, silently discarding every frame while commands and
        # notices still work perfectly. That looks like "connected but no data"
        # with nothing to point at.
        schema_asked = 0.0
        try:
            ser.write(b"SCHEMA\n")
            ser.flush()
            schema_asked = time.time()
        except serial.SerialException:
            pass
        buf = b""
        # The first few seconds are also checked for XBee API frames: a pit
        # radio that saved AP=1 (an old GUI bug, or XCTU) boots in API mode and
        # wraps everything in 0x7E frames, so nothing decodes and commands are
        # ignored. Seen once per connection, it is put back in transparent
        # mode and that is saved.
        probe = bytearray()
        probe_until = time.time() + 3.0
        try:
            while self._running:
                # Re-ask for the schema until it arrives. Every 2 s, and only
                # while it is still missing, so a car that answered first time
                # is never asked twice.
                if (not self.decoder.have_schema
                        and time.time() - schema_asked > 2.0):
                    try:
                        ser.write(b"SCHEMA\n")
                        ser.flush()
                    except serial.SerialException:
                        pass
                    schema_asked = time.time()

                # Drain any queued commands first so a button press goes out
                # promptly rather than waiting on the next read timeout.
                while True:
                    try:
                        out = self._tx.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        ser.write(out.encode("ascii"))
                        ser.flush()
                    except serial.SerialException as exc:
                        self.status.emit(f"Send failed: {exc}")

                chunk = ser.read(4096) or ser.read(1)
                if not chunk:
                    continue
                if probe_until:
                    probe += chunk
                    if xbee_config.looks_like_api(bytes(probe)):
                        probe_until = 0
                        self.status.emit("The pit radio is in API mode - "
                                         "switching it to transparent and "
                                         "saving that...")
                        ok = xbee_config.force_transparent(ser)
                        self.status.emit(
                            "Pit radio switched to transparent mode and saved"
                            if ok else
                            "Could not take the pit radio out of API mode: "
                            "telemetry cannot be read until its AP is 0")
                        ser.reset_input_buffer()
                        buf = b""
                        schema_asked = 0.0      # ask again: the first was lost
                        continue
                    if time.time() > probe_until or len(probe) > 16384:
                        probe_until = 0
                        probe = None
                buf += chunk
                buf = self._consume_frames(buf)
                while b"\n" in self._text:
                    raw, rest = self._text.split(b"\n", 1)
                    self._text = bytearray(rest)
                    text = raw.decode("ascii", errors="replace").strip()
                    if not text:
                        continue
                    if self._schema_line(text):
                        continue
                    self.lines_seen += 1
                    if text.startswith("#"):
                        # Replayed from the car's SD log. Same format, different
                        # prefix so it is never mistaken for "now".
                        row = parse_line("$" + text[1:])
                        if row:
                            self._resolve_gap(row)
                            self.backfill_row.emit(row)
                        continue
                    row = parse_line(text)
                    if row:
                        self._track_seq(row, 1)
                        self.row_ready.emit(row)
                    elif not text.startswith("$"):
                        # Firmware chatter (boot log, !ACK): expected, not a
                        # parse failure - counting it as one made the status
                        # bar's error tally meaningless.
                        self.notice.emit(text)
                    else:
                        self.parse_failures += 1
        except serial.SerialException as exc:
            self.status.emit(f"Serial error: {exc}")
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self.status.emit("Disconnected")

    def _schema_line(self, text):
        """Absorb the channel table as it streams in."""
        if text.startswith("!SCHEMA"):
            self._schema_tmp = []
            self._schema_mask = None
            self._in_schema = True
            return True
        if self._in_schema:
            if text.startswith("!ENDSCHEMA"):
                self._in_schema = False
                if self._schema_tmp:
                    self.decoder.set_schema(self._schema_tmp, self._schema_mask)
                    mask = self._schema_mask
                    self.radio_channels.emit(
                        {c["name"]: mask is None or bool(mask >> c["id"] & 1)
                         for c in self._schema_tmp})
                    sent = (len(self._schema_tmp) if mask is None else
                            sum(1 for c in self._schema_tmp
                                if mask >> c["id"] & 1))
                    self.status.emit("schema: %d channels, %d on the radio"
                                     % (len(self._schema_tmp), sent))
                return True
            if text.startswith("!RADIOMASK,"):
                try:
                    self._schema_mask = int(text.split(",", 1)[1], 16)
                except ValueError:
                    pass
                return True
            if parse_schema_line(text, self._schema_tmp):
                return True
        return False

    def _consume_frames(self, buf):
        """Split the byte stream into binary frames and interleaved ASCII.

        The two share the wire: frames carry telemetry, while acknowledgements,
        the schema and the boot log stay as text. They separate cleanly because
        the sync word is two high bytes (0xA5 0x5A), which 7-bit ASCII can never
        contain - so a sync match is either a real frame or corruption, and the
        CRC settles which.

        Everything that is not part of a frame is appended to self._text rather
        than discarded. An earlier version returned only the bytes after the
        last frame, which silently threw away every ASCII reply that happened to
        arrive between two frames - including the schema, so nothing could be
        decoded at all.
        """
        i = 0
        while True:
            j = buf.find(BIN_SYNC, i)
            if j < 0:
                keep = max(i, len(buf) - 1)      # a sync may straddle the edge
                self._text += buf[i:keep]
                return buf[keep:]
            if len(buf) < j + 3:
                self._text += buf[i:j]
                return buf[j:]
            ln = buf[j + 2]
            end = j + 3 + ln + 2
            if len(buf) < end:
                self._text += buf[i:j]           # wait for the rest of the frame
                return buf[j:]
            body = buf[j + 2:j + 3 + ln]
            want = buf[end - 2] | (buf[end - 1] << 8)
            if crc16(body) != want:
                self.crc_failures += 1
                self.decoder.crc_rejects += 1
                self._text += buf[i:j + 1]       # false sync: it was just data
                i = j + 1
                continue
            self._text += buf[i:j]
            row = self.decoder.decode(body)
            if row is not None:
                self.lines_seen += 1
                if row.pop("_replay", False):
                    row.pop("_stride", None)
                    self._resolve_gap(row)
                    self.backfill_row.emit(row)
                else:
                    self.stride = row.pop("_stride", 1)
                    self._track_seq(row, self.stride)
                    self.row_ready.emit(row)
            i = end

    @staticmethod
    def _multiples(a, b, s):
        """How many multiples of s lie in a..b."""
        return max(0, b // s - (a - 1) // s) if b >= a else 0

    def _track_seq(self, row, stride=1):
        """Record which frames never arrived, from the gaps in the counter.

        At a radio stride s only multiples of s are sent, so the frames
        missing between prev and seq are the multiples of s strictly between
        them. Taking the multiples rather than "seq > prev + s" also makes a
        rate change harmless: 101 at 40 Hz then 104 at 10 Hz is no gap.
        """
        seq = row.get("seq")
        if seq is None:
            return
        seq = int(seq)
        prev = self.last_seq
        if prev is not None and seq < prev - RESUME_REBOOT_SLACK:
            # The counter went BACKWARDS by more than jitter could explain, so
            # the car restarted and its log is a new file. Anything "missing" is
            # from a session that no longer exists; re-baseline instead of
            # asking for a range the car cannot serve.
            self.status.emit("car restarted (seq %d after %d) - not backfilling"
                             % (seq, prev))
            self.gaps.clear()
            self.frames_missed = 0
            self.last_seq = seq
            return
        if prev is not None and seq > prev + 1:
            a, b = prev + 1, seq - 1
            missing = self._multiples(a, b, stride)
            seconds = (b - a + 1) / CAR_TICK_HZ
            if missing and seconds > RESUME_MAX_BACKFILL_S:
                # Past the cap, say so rather than quietly flooding the radio.
                self.status.emit(
                    "gap of %.0f s exceeds the %.0f s backfill limit - skipped"
                    % (seconds, RESUME_MAX_BACKFILL_S))
            elif missing:
                self.gaps.append((a, b, stride))
                self.frames_missed += missing
        if prev is None or seq > prev:
            self.last_seq = seq

    def _resolve_gap(self, row):
        """Shrink the outstanding gap list as replayed frames come back."""
        seq = row.get("seq")
        if seq is None:
            return
        seq = int(seq)
        out = []
        for a, b, s in self.gaps:
            if a <= seq <= b:
                self.frames_missed = max(0, self.frames_missed - 1)
                # Keep only the pieces that still hold a frame to ask for.
                if self._multiples(a, seq - 1, s):
                    out.append((a, seq - 1, s))
                if self._multiples(seq + 1, b, s):
                    out.append((seq + 1, b, s))
            else:
                out.append((a, b, s))
        self.gaps = out

    def drop_gap(self, first):
        """Give up on the gap holding frame `first`: the car cannot serve it.

        Containment, not equality: newest_gap() asks for the END of a gap, so
        `first` is usually inside it rather than its first frame.
        """
        out = []
        for a, b, s in self.gaps:
            if a <= first <= b:
                self.frames_missed = max(
                    0, self.frames_missed - self._multiples(a, b, s))
            else:
                out.append((a, b, s))
        self.gaps = out

    def newest_gap(self, max_frames=400):
        """(first, last, stride) of the next range worth asking for: the most
        RECENT missing frames, at most `max_frames` of them so one request can
        finish.

        Newest first, because the car's index is a moving window (~54 min)
        and its RAM ring holds the last ~20 s: over hours of racing an old gap
        would only age out while it was being served, and the frames that
        matter on the pit wall are the latest ones. Older gaps are served
        when nothing newer is missing, or refused by the car and dropped.
        """
        if not self.gaps:
            return None
        a, b, s = max(self.gaps, key=lambda g: g[1])
        return max(a, b - max_frames * s + 1), b, s

    def link_stats(self):
        """(received, missed, loss_percent, open_gap_count)."""
        got = self.lines_seen - self.parse_failures
        total = got + self.frames_missed
        loss = (100.0 * self.frames_missed / total) if total else 0.0
        return got, self.frames_missed, loss, len(self.gaps)

    def stop(self):
        self._running = False
        self.wait(1500)


class TelemetryWindow(QtWidgets.QMainWindow):
    # Emitted when a connection attempt fails, so the tab that owns the
    # buttons can un-latch them instead of claiming a live link.
    port_failed = QtCore.Signal()
    def __init__(self):
        super().__init__()
        self.setWindowTitle("tsl_daq telemetry")
        self.resize(1200, 760)

        self.reader = None
        self.start_time = None
        # Preallocated columns, not deques. Plotting slices these directly, so a
        # redraw is a zero-copy view rather than rebuilding an array per frame
        # per channel - that conversion was what made the UI crawl as data grew.
        self.names = [LEGACY_NAMES.get(name, name) for name, kind in FIELDS
                      if kind != "text"]
        self.names += [name for name, _unit in CAR_FIELDS]
        self.names = _unique(self.names)
        # The PC's own lap distance and delta, from projecting GPS onto an OSM
        # centreline. The car now computes both itself and sends them under the
        # names above, so these are kept separately rather than overwriting
        # them: the two are derived completely differently - the car integrates
        # Doppler ground speed, the PC projects position onto a known track -
        # and plotting them together is the only way to check one against the
        # other. The car's values win wherever one number is needed, because
        # they are what the driver's HUD shows and they survive a radio dropout.
        self.names.append("lapDistOsm")
        self.names.append("deltaBestOsm")
        self.data = {name: np.full(CAPACITY, np.nan) for name in self.names}
        self.count = 0
        self.curves = {}
        self.gpu = False         # set for real in _build_ui; defined up here so
                                 # a widget signal firing mid-construction can't
                                 # reach _rebuild_curves before it exists
        # Car-side race-control state, as last ACKed by the firmware. Unknown
        # until the car answers, so the panel starts with nothing selected.
        self.car_flag = None
        self.car_pit = False
        self.car_pit_speed = 0       # pit limit the car has ACKed, mph
        self._last_seq_seen = None   # survives disconnect, for resume backfill
        # Set by whoever else can hold the port (the Device tab). Returns a
        # reason string to refuse a connect, or None to allow it.
        self.port_guard = None
        # Called after this tab connects or disconnects, so the Device tab can
        # grey out its own button.
        self.conn_changed = None
        self.car_logging = None      # None = not yet reported by the car
        self.car_log_file = None
        self.track_defs = {}      # id -> name, from the "TRACKS" listing
        # id -> (name, source) from the paced "VENUES" listing, which is what
        # the override dropdown is built from. The total the car reported is
        # kept separately so a missing line can be told from a short table.
        self.venue_defs = {}
        self.venue_total = None
        self._venue_repairs = 0
        # Retries that do not depend on the terminator arriving. See
        # _venue_retry: the paced listing can be lost whole, and the existing
        # repair only runs on "!ENDVENUES".
        self._venue_asks = 0
        self._venue_probe_done = False
        self._venue_timer = None
        self.car_track = None     # (name, "forced"|"auto") or None
        self.triad = None         # last !TRIAD / !TRIADSTAT from the car
        self.car_best = 0.0
        self.car_best_locked = False
        # Which venue the reference lap in use belongs to, from "!BEST".
        # "" from a car too old to say, "any" for an untagged upload.
        self.car_best_track = ""
        self.track = None                 # live projection target, if chosen
        self.projector = None
        self._needs_sort = False          # backfill arrives out of order
        self._lap_start_t = None           # uptime when the current lap began
        self._last_lap_count = None
        self._fill_busy = False
        self._fill_until = 0.0
        self._fill_last_a = None          # first frame of the last request
        self._fill_tries = 0              # times that same request was made
        self._fill_problem = None         # why backfill is not happening
        self.rows_received = 0
        self._last_rate_check = time.time()
        self._rows_at_last_check = 0

        self._build_ui()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh_plot)
        self.timer.start(PLOT_INTERVAL_MS)

    @staticmethod
    def _enable_gpu(view):
        """Point a pyqtgraph view at an OpenGL viewport. True if it took.

        Use pyqtgraph's own useOpenGL() rather than setViewport(QOpenGLWidget())
        by hand - the manual route leaves the view wired up wrongly and renders
        an empty framebuffer, which benchmarks beautifully because it is drawing
        nothing at all.
        """
        if not USE_GPU:
            return False
        try:
            view.useOpenGL(True)
            return True
        except Exception as exc:                  # no GL, remote session, driver
            print(f"GPU rendering unavailable ({type(exc).__name__}: {exc}); "
                  f"using CPU raster", file=sys.stderr)
            return False

    # Single-character commands the firmware understands on the radio link.
    # Must match the *_CMD defines in tsl_daq_tlm_hud.ino.
    CMD_GREEN, CMD_YELLOW, CMD_RED = "G", "Y", "R"
    CMD_PIT, CMD_PIT_CLEAR = "P", "C"
    # The car still understands 'X' (close the log
    # before power-off), but it is no longer on a button: that slot now
    # starts and stops logging, which is what gets used every session.

    FLAG_STYLES = {
        "G": ("GREEN",  "#1f7a1f", "#d8ffd8"),
        "Y": ("YELLOW", "#b58900", "#fff6cc"),
        "R": ("RED",    "#a11111", "#ffd9d9"),
    }

    def _build_race_control(self):
        """Pit-wall -> car commands. Flags, pit board, and safe shutdown.

        The car's state shown here is what the firmware ACKed, not what we sent,
        so a command lost over the radio shows as un-acknowledged rather than
        silently looking applied.
        """
        box = QtWidgets.QGroupBox("Race Control")
        v = QtWidgets.QVBoxLayout(box)
        v.setSpacing(4)

        flags = QtWidgets.QHBoxLayout()
        flags.setSpacing(4)
        self.flag_buttons = {}
        for code in ("G", "Y", "R"):
            label, bg, fg = self.FLAG_STYLES[code]
            b = QtWidgets.QPushButton(label)
            b.setCheckable(True)
            b.setStyleSheet(
                f"QPushButton{{padding:6px;font-weight:bold;}}"
                f"QPushButton:checked{{background:{bg};color:{fg};}}")
            b.clicked.connect(lambda _=False, c=code: self._send_command(c))
            self.flag_buttons[code] = b
            flags.addWidget(b)
        v.addLayout(flags)

        # Pit lane limit, sent WITH the pit call rather than separately: a pit
        # board showing a stale speed from the previous circuit is worse than
        # one showing none. Capped at 99 because the car carries it as a
        # uint8_t and no circuit's pit limit comes near that.
        pit_row = QtWidgets.QHBoxLayout()
        pit_row.setSpacing(4)
        self.pit_btn = QtWidgets.QPushButton("PIT NOW")
        self.pit_btn.setCheckable(True)
        self.pit_btn.setStyleSheet(
            "QPushButton{padding:6px;font-weight:bold;}"
            "QPushButton:checked{background:#1565c0;color:white;}")
        self.pit_btn.clicked.connect(self._toggle_pit)
        self.pit_speed = QtWidgets.QSpinBox()
        self.pit_speed.setRange(0, 99)
        self.pit_speed.setValue(DEFAULT_PIT_SPEED_MPH)
        self.pit_speed.setSuffix(" mph")
        self.pit_speed.setToolTip(
            "Pit lane speed limit, sent with the pit call. 0 shows no limit.")
        pit_row.addWidget(self.pit_btn, 1)
        pit_row.addWidget(self.pit_speed)
        v.addLayout(pit_row)

        # SD logging. Each start opens a NEW file on the car, so a stint is
        # never appended to an earlier one.
        self.log_btn = QtWidgets.QPushButton("Start logging")
        self.log_btn.setCheckable(True)
        self.log_btn.setStyleSheet(
            "QPushButton{padding:6px;font-weight:bold;}"
            "QPushButton:checked{background:#c62828;color:white;}")
        self.log_btn.clicked.connect(self._toggle_logging)
        v.addWidget(self.log_btn)

        self.log_status = QtWidgets.QLabel("logging: unknown")
        self.log_status.setWordWrap(True)
        self.log_status.setStyleSheet("color:#909090;")
        v.addWidget(self.log_status)

        # The receiver itself, not the fix: "no data" and "no satellites" look
        # the same on every plot but need opposite remedies.
        self.gps_status = QtWidgets.QLabel()
        self.gps_status.setWordWrap(True)
        v.addWidget(self.gps_status)
        self._gps_silent_at = None       # when the car last said !GPS,0
        self._gps_shown = None
        self._show_gps(None)

        self.race_status = QtWidgets.QLabel("car: no ack yet")
        self.race_status.setWordWrap(True)
        self.race_status.setStyleSheet("color:#909090;")
        v.addWidget(self.race_status)
        return box

    def _build_lap_control(self):
        """Track selection and best-lap reference on the car.

        The car detects the venue and direction itself on the first start/finish
        crossing, so this is an override, not a requirement - it exists for the
        cases auto-detection cannot cover: starting the clock before a first lap
        has completed, and the two configurations that share a line.
        """
        box = QtWidgets.QGroupBox("Lap Timing")
        v = QtWidgets.QVBoxLayout(box)
        v.setSpacing(4)

        # car_track_combo, NOT track_combo: the View selector below also used
        # that name, the later assignment won, and this one became unreachable
        # - so clicking it sent nothing to the car and a venue could not be
        # cleared from the GUI at all.
        self.car_track_combo = QtWidgets.QComboBox()
        self.car_track_combo.setToolTip(
            "Override the car's auto-detection.\n\n"
            "The car names the venue itself, but only once it has CROSSED the "
            "start/finish line - so until the first crossing of a session "
            "there is no lap clock, no sector split and no distance axis. "
            "Picking a venue here starts all three immediately, and it is the "
            "only way to choose between two configurations that share a "
            "line.\n\n"
            "The list is the car's own table, so it includes every venue read "
            "off the SD card; each entry says where its centreline came "
            "from.\n\n"
            "\"auto-detect\" hands it back to the car AND clears the "
            "reference lap.")
        self.car_track_combo.addItem("auto-detect", "AUTO")
        # A method, not a lambda sending currentData() blind: the list now
        # holds entries that are not venue ids - an explanation, a venue the
        # car does not have, and "force by number" - and each needs its own
        # answer rather than "TRACK None" going down the wire.
        self.car_track_combo.activated.connect(self._car_track_pick)
        v.addWidget(self.car_track_combo)

        self.venue_note = QtWidgets.QLabel("")
        self.venue_note.setWordWrap(True)
        self.venue_note.setStyleSheet("color:#909090;")
        self.venue_note.setVisible(False)
        v.addWidget(self.venue_note)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(4)
        for label, arg, tip in (
                ("Lock", "LOCK", "Pin the current reference; a faster lap will "
                                 "not replace it"),
                ("Auto", "AUTO", "Let any faster lap become the reference"),
                ("Clear", "CLEAR", "Delete the reference lap for this track, on the "
                                   "card too. Other tracks keep theirs")):
            b = QtWidgets.QPushButton(label)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, a=arg: self._send_line("BEST " + a))
            row.addWidget(b)
        v.addLayout(row)

        self.lap_status = QtWidgets.QLabel("car: no track")
        self.lap_status.setWordWrap(True)
        self.lap_status.setStyleSheet("color:#909090;")
        v.addWidget(self.lap_status)

        # Fill it NOW, not only when the car answers. Without this a fresh
        # launch with no car shows a bare "auto-detect" - no override to
        # reach for and nothing saying why the list is empty, which is the
        # state this whole control was reported for. Safe here: the fields
        # _fill_track_combo reads are all set in __init__ before _build_ui().
        self._fill_track_combo()
        return box

    def _send_line(self, text):
        """Send a multi-character command and note it in the status bar."""
        if not (self.reader and self.reader.isRunning()):
            self.lap_status.setText("not connected - command not sent")
            return
        self.reader.send(text + "\n")
        self.status_bar.showMessage(f"sent '{text}'", 2000)

    @staticmethod
    def _ms(v):
        """Milliseconds as m:ss.mmm, or a dash when the car sent a zero.

        A zero means that sector was never crossed - an out-lap joined part way
        round, say - and showing it as 0:00.000 would read as an impossibly
        fast sector rather than a missing one.
        """
        if not v:
            return "-"
        m, rem = divmod(int(v), 60000)
        return "%d:%06.3f" % (m, rem / 1000.0) if m else "%.3f" % (rem / 1000.0)

    def _fill_lap_table(self):
        """Rebuild the lap table, newest at the bottom, best lap in bold."""
        nums = sorted(self.lap_rows)
        self.lap_table.setRowCount(len(nums))
        # Only laps the car would let be a best: a crossing at walking pace can
        # time a lap seconds out.
        good = [n for n in nums if self.lap_rows[n][4]]
        times = [self.lap_rows[n][0] for n in good if self.lap_rows[n][0] > 0]
        best = min(times) if times else None
        # Best sector times too: the sum of them is the theoretical best lap,
        # which is the number that tells a driver where the time actually is.
        bestsec = []
        for c in range(1, 4):
            vals = [self.lap_rows[n][c] for n in good if self.lap_rows[n][c] > 0]
            bestsec.append(min(vals) if vals else None)
        for r, n in enumerate(nums):
            v = self.lap_rows[n]
            cells = [str(n), self._ms(v[0])] + [self._ms(x) for x in v[1:4]]
            for c, text in enumerate(cells):
                it = QtWidgets.QTableWidgetItem(text)
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                if not v[4]:
                    it.setForeground(QtGui.QBrush(QtGui.QColor("#888")))
                    it.setToolTip("Counted, but not timed well enough to be a "
                                  "best: slow over the line, or not a full lap")
                mark = v[4] and ((c == 1 and best is not None and v[0] == best)
                                 or (1 <= c - 1 <= 3 and bestsec[c - 2] is not None
                                     and v[c - 1] == bestsec[c - 2]
                                     and v[c - 1] > 0))
                if mark:
                    f = it.font()
                    f.setBold(True)
                    it.setFont(f)
                self.lap_table.setItem(r, c, it)
        self.lap_table.resizeColumnsToContents()
        if nums:
            self.lap_table.scrollToBottom()
        head = "<b>Laps</b>"
        if best:
            head += "   best %s" % self._ms(best)
        if all(x for x in bestsec):
            head += "   theoretical %s" % self._ms(sum(bestsec))
        if self.car_sectors:
            head += "<br><span style='color:#888'>sectors at %.0f / %.0f m</span>" % (
                self.car_sectors[0], self.car_sectors[1])
        self.lap_header.setText(head)
        self.clear_laps_btn.setEnabled(bool(self.lap_rows))

    def _clear_laps(self):
        """Empty the lap table. Nothing is sent to the car.

        The car's lap log is its own record and there is no command to clear
        it, so what this clears is the VIEW: the rows, their sector times, and
        the best / theoretical-best line derived from them. That makes it
        recoverable - "LAPS" replays the whole log - which is the right
        default for a button whose job is to stop a previous run's rows being
        read as this one's. Discarding the car's REFERENCE lap is a different,
        destructive operation and keeps its own button ("Clear" in Lap Timing,
        which sends BEST CLEAR).

        The sector BOUNDARIES survive deliberately. They are configuration the
        car reported with !SEC, not times, and dropping them would only hide
        where the splits are until the car next happened to mention it.
        """
        self.lap_rows.clear()
        self._fill_lap_table()
        self.status_bar.showMessage(
            'lap table cleared - the car still has its lap log ("LAPS" '
            'replays it)', 5000)

    def _request_track_table(self):
        """Ask the car which tracks it knows. Its table is the authority -
        hardcoding the list here would silently drift from the firmware.

        "VENUES", not "TRACKS": the same names, but sent one short line per
        100 ms out of spare airtime instead of as one 600-1200 byte burst into
        a link that is also carrying 40 Hz telemetry and the five other
        questions below. The burst lost lines - a venue would simply be absent
        from the dropdown with nothing to say so.
        """
        if self.reader and self.reader.isRunning():
            self.track_defs = {}
            self.venue_defs = {}
            self.venue_total = None
            self._venue_repairs = 0
            self._venue_asks = 1
            self._venue_probe_done = False
            self.reader.send("VENUES\n")
            self._arm_venue_retry(4000)
            self.reader.send("RATE\n")       # the selector shows the car's
            self.reader.send("TRACK\n")
            self.reader.send("BEST\n")
            self.reader.send("LOG\n")
            self.reader.send("SEC\n")
            # The car keeps its own lap table; ask for it rather than relying
            # on having heard every "!LAP" push. Over a radio we will not have,
            # and one lost line is a missing row with nothing to say so.
            self.lap_rows = {}
            self.reader.send("LAPS\n")

    # How the car's one-word source becomes something to read in a dropdown.
    # "card" and "file" both mean the venue came off the SD card as its own
    # .TRK file - they differ only in whether its points are the ones
    # currently in the car's SRAM, which is not a distinction the driver
    # picking a venue has any use for.
    VENUE_SOURCE = {
        "card": "SD card",
        "file": "SD card",
        "flash": "built in",
        "upload": "uploaded",
        "none": "no centreline",
        # Not a source the car sends: what a venue learned from a "!TRACK"
        # reply gets, because that reply carries the id and the name but says
        # nothing about where the centreline came from.
        "?": "source not known",
    }

    def _end_venues(self):
        """The listing ended. Ask again for any line that did not arrive.

        One line per missing venue, which is the point of the index riding
        along: a lost name costs 25 bytes to recover instead of the whole
        listing. Bounded, because a link dropping most of what it is sent
        should not be answered with an unending stream of requests.
        """
        missing = [i for i in range(self.venue_total or 0)
                   if i not in self.venue_defs]
        if missing and self._venue_repairs < 3 and self.reader \
                and self.reader.isRunning():
            self._venue_repairs += 1
            for i in missing[:8]:
                self.reader.send("VENUES %d\n" % i)
            self.status_bar.showMessage(
                "re-asking the car for %d venue name(s) the radio lost"
                % len(missing), 4000)
        self._fill_track_combo()

    def _fill_track_combo(self):
        """Rebuild the override selector from the car's table.

        This is the ONE control that can tell the car where it is. The car
        detects the venue itself on the first start/finish crossing, so before
        that - the whole of an out-lap, and the whole of a session that has not
        started - "auto-detect" means "no venue, no lap clock, no distance
        axis". Picking one here is how a driver gets those before the first
        crossing, and the only way to choose between two configurations that
        share a start/finish line.

        Built from the paced "VENUES" listing, falling back to the "TRACKS"
        one so a car running older firmware still fills the list.
        """
        want = self.car_track_combo.currentData()
        self.car_track_combo.blockSignals(True)
        self.car_track_combo.clear()
        self.car_track_combo.addItem("auto-detect", "AUTO")
        named = set()
        if self.venue_defs:
            for tid in sorted(self.venue_defs):
                name, src = self.venue_defs[tid]
                where = self.VENUE_SOURCE.get(src, src)
                named.add(name.lower())
                self.car_track_combo.addItem("%s  -  %s" % (name, where), tid)
                self.car_track_combo.setItemData(
                    self.car_track_combo.count() - 1,
                    "Force the car to time laps at %s.\n\nCentreline: %s."
                    % (name, where), QtCore.Qt.ToolTipRole)
        else:
            for tid in sorted(self.track_defs):
                named.add(str(self.track_defs[tid]).lower())
                self.car_track_combo.addItem(self.track_defs[tid], tid)

        # Venues this PC knows that the car's table does not. Shown, because
        # an absent row is indistinguishable from a car that has the venue and
        # a listing that lost the line - and DISABLED, because there is no id
        # to force: "TRACK" takes a number the car assigns, so a venue the car
        # has never enumerated cannot be selected, only uploaded.
        #
        # ONLY once the car's table is believed COMPLETE - a terminator seen
        # and every line of it in hand. With no link, mid-listing, or knowing
        # one venue because a forced number came back named, the table is
        # UNKNOWN, and listing the rest as "upload it first" asserts something
        # not in evidence. That is the same mistake as the bare "auto-detect"
        # this is meant to fix, pointed the other way.
        local = []
        if (self.venue_total is not None
                and len(self.venue_defs) >= self.venue_total):
            try:
                local = [n for n in lt.Track.available()
                         if n.lower() not in named]
            except Exception:                        # noqa: BLE001
                # Never let a missing tracks directory take the whole Lap
                # Timing box down - the car's list is what matters here.
                local = []
        if local:
            self.car_track_combo.addItem("--- not on the car ---", None)
            self._disable_last_item()
            for n in local:
                self.car_track_combo.addItem("%s  -  upload it first" % n, None)
                self._disable_last_item(
                    "This PC has a centreline for %s but the car's table does "
                    "not list it, so there is no venue number to force.\n\n"
                    "Write it to the card from the Track Editor (\"Write card "
                    "file\"), or send it with \"Upload to car\"." % n)

        # Always last, and always present: a number is the ONE override that
        # works with no listing at all. The firmware parses "TRACK <n>" with
        # strtoul and checks it against trackSlots(), so a wrong number is
        # refused with "!ERR,no such track" rather than acted on.
        self.car_track_combo.addItem("Force venue number...", "ASK")
        self.car_track_combo.setItemData(
            self.car_track_combo.count() - 1,
            "Type the car's venue number directly. Use this when the venue "
            "list has not arrived - the car validates the number and its "
            "reply names the venue, which also fills in this list.",
            QtCore.Qt.ToolTipRole)

        idx = self.car_track_combo.findData(want)
        self.car_track_combo.setCurrentIndex(max(0, idx))
        self.car_track_combo.blockSignals(False)
        # Say how complete the list is. A dropdown that is quietly one venue
        # short looks exactly like a car that does not have that venue.
        have, total = len(self.venue_defs), self.venue_total
        self.lap_header_hint = (
            "%d of %d venue names arrived" % (have, total)
            if total is not None and have < total else "")
        self._show_venue_reason()

    def _disable_last_item(self, tip=None):
        """Make the item just added a label rather than a choice."""
        i = self.car_track_combo.count() - 1
        m = self.car_track_combo.model()
        it = m.item(i) if hasattr(m, "item") else None
        if it is not None:
            it.setEnabled(False)
        if tip:
            self.car_track_combo.setItemData(i, tip, QtCore.Qt.ToolTipRole)

    def _venue_reason(self):
        """Why the car's half of the list is empty, in the user's terms.

        Four situations produced an identical bare "auto-detect" before this,
        and the difference between them is the difference between "wait",
        "reconnect", "drive" and "put the files on the card".
        """
        if self.venue_defs:
            return ""
        if not (self.reader and self.reader.isRunning()):
            return ("Not connected, so the car's venue list is unknown - "
                    "connect on the Device tab. \"Force venue number...\" "
                    "needs a link too.")
        if self.venue_total == 0:
            return ("The car reports NO venues: its table is empty, so there "
                    "is nothing to force. Put the .TRK files in /TRACKS on "
                    "the SD card, or send one with \"Upload to car\".")
        if self.track_defs:
            return ("The car answered the older \"TRACKS\" listing but not "
                    "\"VENUES\"; the names shown came from that.")
        if self._venue_probe_done:
            return ("Asked %d times and probed every slot; the car has not "
                    "named a venue. If it is streaming telemetry the table is "
                    "genuinely empty - the paced listing only advances on "
                    "telemetry ticks, so check frames are arriving."
                    % self._venue_asks)
        return "Waiting for the car's venue list..."

    def _show_venue_reason(self):
        text = self._venue_reason()
        self.venue_note.setText(text)
        self.venue_note.setVisible(bool(text))

    def _arm_venue_retry(self, ms):
        if self._venue_timer is None:
            self._venue_timer = QtCore.QTimer(self)
            self._venue_timer.setSingleShot(True)
            self._venue_timer.timeout.connect(self._venue_retry)
        self._venue_timer.start(ms)

    def _venue_retry(self):
        """Re-ask for the listing without needing its terminator.

        `_end_venues` repairs individual missing lines, but it only runs on
        "!ENDVENUES" - so the one case it cannot help with is the listing being
        lost whole, which is also the case that empties the dropdown. This is
        the outer loop for that.

        The second attempt PROBES each slot with "VENUES <i>" rather than
        asking for the listing again. The firmware answers those immediately
        from the command handler, outside venueService()'s one-line-per-four-
        telemetry-ticks pacing - so they arrive even when no telemetry is
        flowing, which is every bench session with the engine off.
        """
        if self.venue_defs or not (self.reader and self.reader.isRunning()):
            self._show_venue_reason()
            return
        if self._venue_asks >= 3:
            self._venue_probe_done = True
            self._show_venue_reason()
            return
        self._venue_asks += 1
        if self._venue_asks == 2:
            self.reader.send("VENUES\n")
            self.status_bar.showMessage(
                "no venue list yet - asking the car again", 3000)
        else:
            # TRACK_MAX is 16 on the car, plus the two upload slots.
            for i in range(18):
                self.reader.send("VENUES %d\n" % i)
            self.status_bar.showMessage(
                "no venue list yet - probing each venue slot", 3000)
            self._venue_probe_done = True
        self._arm_venue_retry(5000)
        self._show_venue_reason()

    def _car_track_pick(self, index):
        """Act on a selection, which is not always a venue id.

        Reads the item that was ACTIVATED rather than whatever is current.
        Qt's activated(int) makes the two agree, but re-reading currentData()
        means a rebuild between the click and this call sends the wrong venue -
        and this combo now rebuilds itself from the car's replies.
        """
        data = self.car_track_combo.itemData(index)
        if data is None:
            # A label row. Qt will not normally let one be chosen, but a
            # keyboard selection can land on it; put the box back.
            self._sync_car_track_selection()
            return
        if data == "ASK":
            self._force_venue_number()
            return
        self._send_line("TRACK " + str(data))

    def _sync_car_track_selection(self):
        """Point the box at the venue the car says it is using."""
        want = "AUTO"
        if self.car_track is not None:
            for tid, (name, _src) in self.venue_defs.items():
                if name == self.car_track[0]:
                    want = tid
                    break
        i = self.car_track_combo.findData(want)
        self.car_track_combo.blockSignals(True)
        self.car_track_combo.setCurrentIndex(max(0, i))
        self.car_track_combo.blockSignals(False)

    def _force_venue_number(self):
        """Force a venue by its number on the car.

        The override of last resort, and the only one that needs nothing to
        have arrived first. The car validates the number against its own
        table - a wrong one comes back "!ERR,no such track" and changes
        nothing - and its "!TRACK" reply names the venue, which is then folded
        into the dropdown so the next pick can be made by name.
        """
        self._sync_car_track_selection()
        if not (self.reader and self.reader.isRunning()):
            self.status_bar.showMessage(
                "not connected - cannot force a venue", 4000)
            return
        hi = (self.venue_total - 1) if self.venue_total else 17
        n, ok = QtWidgets.QInputDialog.getInt(
            self, "Force venue number",
            "The car numbers its venues in the order it reads them: compiled-in\n"
            "first, then the .TRK files on the card. Send \"VENUES\" on the\n"
            "Device tab to see the numbering.\n\n"
            "The car refuses a number it does not have, so nothing is at risk.\n\n"
            "Venue number:", 0, 0, max(0, hi), 1)
        if not ok:
            return
        self._send_line("TRACK %d" % n)
        self._sync_lap_status()

    lap_header_hint = ""          # set when a venue listing came up short

    def _sync_lap_status(self):
        if self.car_track is None:
            where = "no track yet - pick one above to start timing"
        else:
            where = "%s (%s)" % self.car_track
        best = ("best %.3f s%s" % (self.car_best,
                                   " LOCKED" if self.car_best_locked else "")
                if self.car_best > 0 else "no best lap")
        # The car uses a reference only where its venue tag matches, and older
        # firmware holds just one, so a time with no venue beside it is half the story: at the
        # wrong track that "best" produces no delta at all.
        if self.car_best > 0 and self.car_best_track:
            here = self.car_track[0] if self.car_track else None
            if self.car_best_track == "any":
                best += " (any venue)"
            elif here and self.car_best_track != here:
                best += " (for %s - NOT this venue, so no delta)" \
                        % self.car_best_track
            else:
                best += " (%s)" % self.car_best_track
        text = "car: %s  |  %s" % (where, best)
        if self.lap_header_hint:
            text += "  |  " + self.lap_header_hint
        self.lap_status.setText(text)

    def _send_command(self, ch):
        """Transmit one command character, if we have a live link."""
        if not (self.reader and self.reader.isRunning()):
            self.race_status.setText("not connected - command not sent")
            self._sync_race_buttons()
            return
        # Terminator required: the firmware is line-based so that commands can
        # carry arguments (GET <file>). A bare character is never dispatched.
        self.reader.send(ch + "\n")
        self.status_bar.showMessage(f"sent '{ch}' - awaiting ack", 2000)
        # Snap the buttons back to the car's last known state. Clicking a
        # checkable button latches it immediately, which would claim the car had
        # applied a command that may never have arrived; the ACK (typically
        # ~30ms away) is what actually moves them.
        self._sync_race_buttons()

    def _toggle_pit(self):
        """Call the driver in, carrying the pit lane limit.

        "PIT <mph>" sets the request and the speed in one command, so the two
        cannot disagree. Withdrawing is still the single 'C'.
        """
        if self.pit_btn.isChecked():
            self._send_line("PIT %d" % self.pit_speed.value())
            # Snap back to the car's ACKed state, as the flag buttons do: a
            # command lost over the radio must not leave the pit wall believing
            # the driver has been called in.
            self._sync_race_buttons()
        else:
            self._send_command(self.CMD_PIT_CLEAR)

    def _show_gps(self, row):
        """GPS state line: no data / no fix / fix. `row` None = nothing known."""
        silent = (self._gps_silent_at is not None
                  and time.time() - self._gps_silent_at < GPS_SILENT_HOLD_S)
        if silent:
            state = ("GPS: NO DATA from the receiver - check its power and "
                     "wiring", "color:#ff5252;font-weight:bold;")
        elif row is None or np.isnan(row.get("fixQual", np.nan)):
            state = ("GPS: unknown", "color:#909090;")
        elif row["fixQual"] == 0:
            state = ("GPS: no fix, searching for satellites", "color:#ffb300;")
        else:
            sats = row.get("numSats", np.nan)
            state = ("GPS: fix" + ("" if np.isnan(sats)
                                   else ", %d satellites" % int(sats)),
                     "color:#66bb6a;")
        if state != self._gps_shown:
            self._gps_shown = state
            self.gps_status.setText(state[0])
            self.gps_status.setStyleSheet(state[1])

    def _toggle_logging(self):
        """Start or stop SD logging on the car.

        The button snaps back to the car's ACKed state rather than latching on
        click, exactly as the flag buttons do: a command lost over the radio
        must not leave the pit wall believing the car is recording when it is
        not. The car replies '!LOG,1,<file>' or '!LOG,0'.
        """
        want = self.log_btn.isChecked()
        self._send_line("LOG 1" if want else "LOG 0")
        self._sync_log_button()

    def _sync_log_button(self):
        """Reflect the car's ACKed logging state, not our intent."""
        on = self.car_logging is True
        self.log_btn.blockSignals(True)
        self.log_btn.setChecked(on)
        self.log_btn.blockSignals(False)
        self.log_btn.setText("Stop logging" if on else "Start logging")
        if self.car_logging is None:
            self.log_status.setText("logging: unknown")
        elif on:
            self.log_status.setText("logging to %s" % (self.car_log_file or "?"))
        else:
            self.log_status.setText("not logging")

    def _on_triad(self, text):
        """Mount-triad progress from the car.

        The unit is remounted between sessions, so the car measures its own
        forward/left/up at boot instead of trusting an uploaded triad - a 61.2
        degree stale one is what ran the Chuckwalla speed state to 23,817 mph.
        Two shapes arrive:

          !TRIAD,n,gain,fwd[3],up[3]                     pushed as it refines
          !TRIADSTAT,state,n,gain,upVsCalDeg,upNorm,fwd[3],lat[3],up[3]

        `gain` is the net vote margin by weight and is the number to watch for
        the forward/reverse decision: it reached 0.93 on track against 0.69 on
        the slow testbed loop. `upNorm` is the separate health check on the
        joint solve - the up column multiplies the constant g, so it must come
        out a unit vector, and 0.997-1.05 is what the real logs give.

        """
        f = text.split(",")
        try:
            if text.startswith("!TRIADSTAT,"):
                state = int(f[1])
                n, gain, up_vs_cal = int(f[2]), float(f[3]), float(f[4])
                up_norm = float(f[5])
                fwd = [float(x) for x in f[6:9]]
                up = [float(x) for x in f[12:15]]
                tag = ("locked" if state == 2
                       else ("solved" if state == 1 else "waiting"))
                extra = (", %.1f deg from CAL UP, |up| %.3f"
                         % (up_vs_cal, up_norm))
            else:
                n, gain = int(f[1]), float(f[2])
                fwd = [float(x) for x in f[3:6]]
                up = [float(x) for x in f[6:9]]
                tag = "solved" if gain >= 0.3 and n >= 3000 else "refining"
                extra = ""
        except (ValueError, IndexError):
            return
        self.triad = dict(n=n, gain=gain, fwd=fwd, up=up, state=tag)
        msg = ("mount triad %s: n=%d gain=%.2f  fwd[%+.3f %+.3f %+.3f]  "
               "up[%+.3f %+.3f %+.3f]%s"
               % (tag, n, gain, fwd[0], fwd[1], fwd[2], up[0], up[1], up[2],
                  extra))
        self.statusBar().showMessage(msg, 15000)

    def _rate_chosen(self, _index):
        """Send the chosen radio rate. The car answers !RATE with what it set."""
        hz = self.rate_combo.currentData()
        if self.reader and self.reader.isRunning():
            self.reader.send("RATE %d\n" % hz)
        else:
            self.status_bar.showMessage(
                "not connected - the car keeps its own rate (10 Hz after a "
                "reboot)", 5000)

    def _on_radio_channels(self, on_radio):
        """Grey out the channels the car logs but does not send on the radio.

        They are still in the SD log; the Lap Analysis tab plots them from
        there. Names the car does not list (the PC's own *Osm channels) are
        left alone.
        """
        for name, (cb, colour) in self.channel_boxes.items():
            sent = on_radio.get(name, True)
            if sent:
                cb.setEnabled(True)
                cb.setStyleSheet(f"color: {colour};")
                cb.setToolTip("")
            else:
                if cb.isChecked():
                    cb.setChecked(False)
                cb.setEnabled(False)
                cb.setStyleSheet("color: #5a5a5a;")
                cb.setToolTip("Logged on the car's SD card at 40 Hz but not "
                              "sent on the radio. Open the log in Lap "
                              "Analysis to plot it.")

    def _on_notice(self, text):
        """Firmware chatter. '!ACK,<cmd>,flag=<F>,pit=<0|1>' carries car state."""
        if text.startswith("!RATE,"):
            try:
                hz = int(text.split(",")[1])
            except (IndexError, ValueError):
                return
            if hz in RADIO_RATES_HZ:
                self.rate_combo.setCurrentIndex(RADIO_RATES_HZ.index(hz))
            self.status_bar.showMessage("car radio rate: %d Hz" % hz, 4000)
            return
        if text.startswith("!FILLEND,"):
            # The car finished a request (or gave up on it): ask for the next
            # gap now instead of waiting out the timeout.
            self._fill_busy = False
            return
        if text.startswith(("!ERR,no log to backfill", "!ERR,requested frames",
                            "!ERR,cannot open log")):
            # The car cannot serve this gap at all (not logging, or the frames
            # predate its index). Say so and drop it, rather than retrying in
            # silence - a refused backfill used to look like no backfill.
            if self.reader and self._fill_last_a is not None:
                self.reader.drop_gap(self._fill_last_a)
            self._fill_busy = False
            self._fill_tries = 0
            why = text.split(",", 1)[1]
            self._fill_problem = "backfill refused: " + why
            self.status_bar.showMessage(self._fill_problem, 10000)
            return
        if text.startswith("!TRIAD,") or text.startswith("!TRIADSTAT,"):
            self._on_triad(text)
            return
        if text.startswith("!TRACKDEF,"):
            f = text.split(",")
            if len(f) >= 3:
                self.track_defs[int(f[1])] = f[2]
            return
        if text == "!ENDTRACKS":
            self._fill_track_combo()
            return
        if text.startswith("!VENUE,"):
            # "!VENUE,<i>,<n>,<name>,<source>" - one venue of the paced
            # listing. The index and total ride along so a lost line is
            # detectable; see _end_venues.
            f = text.split(",")
            if len(f) >= 5:
                try:
                    i, n = int(f[1]), int(f[2])
                except ValueError:
                    return
                self.venue_defs[i] = (f[3].strip(), f[4].strip())
                self.venue_total = n
                # A repaired line arrives on its own, after !ENDVENUES, so the
                # combo has to be rebuilt whenever one lands rather than only
                # at the end of a listing.
                self._fill_track_combo()
            return
        if text.startswith("!ENDVENUES"):
            f = text.split(",")
            try:
                self.venue_total = int(f[1])
            except (ValueError, IndexError):
                pass
            self._end_venues()
            return
        if text.startswith("!TRACK,"):
            f = text.split(",")
            # "-1,auto" means nothing detected yet; otherwise id,name[,forced]
            self.car_track = (None if f[1] == "-1"
                              else (f[2] if len(f) > 2 else f[1],
                                    f[3] if len(f) > 3 else "auto"))
            # The reply carries the id AND the name, so a venue forced by
            # number teaches the dropdown what that number is - the list fills
            # itself even when the paced listing never arrived. Source is
            # unknown from here, hence "?" rather than a guess.
            if f[1] != "-1" and len(f) > 2:
                try:
                    tid = int(f[1])
                except ValueError:
                    tid = None
                if tid is not None and tid not in self.venue_defs:
                    self.venue_defs[tid] = (f[2].strip(), "?")
                    self._fill_track_combo()
            self._sync_lap_status()
            return
        if text.startswith("!BEST,"):
            f = text.split(",")
            try:
                self.car_best = float(f[1])
            except (ValueError, IndexError):
                pass
            if len(f) > 2:
                self.car_best_locked = f[2] == "locked"
            # Appended 2026-10-14: the venue the one stored reference is for,
            # and how many points it holds. Absent from older firmware, which
            # is why this is guarded rather than indexed.
            self.car_best_track = f[3].strip() if len(f) > 3 else ""
            self._sync_lap_status()
            return
        if text.startswith("!GPS,"):
            # Repeated every 5 s while the receiver is silent, once on recovery.
            self._gps_silent_at = (time.time() if text.startswith("!GPS,0")
                                   else None)
            self._show_gps(None)
            return
        if text.startswith("!LOG"):
            f = text.split(",")
            self.car_logging = len(f) > 1 and f[1] == "1"
            self.car_log_file = f[2] if len(f) > 2 else None
            self._sync_log_button()
            self.status_bar.showMessage(text, 6000)
            return
        if text.startswith("!LAP,") or text.startswith("!LAPREC,"):
            # "!LAP,n,lapMs,s1,s2,s3,record" - pushed as a lap completes, and
            # replayed by the "LAPS" command as !LAPREC. Times are milliseconds;
            # record is 0 for a lap that counts but cannot be a best. Absent
            # from firmware before 2026-12-27.
            f = text.split(",")
            try:
                n = int(f[1])
                vals = [int(x) for x in f[2:6]]
            except (IndexError, ValueError):
                return
            while len(vals) < 4:
                vals.append(0)
            vals.append(0 if len(f) > 6 and f[6].strip() == "0" else 1)
            self.lap_rows[n] = vals
            self._fill_lap_table()
            if text.startswith("!LAP,"):
                # A completed lap is worth seeing for longer than ordinary
                # chatter.
                self.status_bar.showMessage(text, 10000)
            return
        if text.startswith("!LAPS,") or text.startswith("!ENDLAPS"):
            return
        if text.startswith("!SEC,"):
            f = text.split(",")
            try:
                self.car_sectors = (float(f[1]), float(f[2]))
            except (IndexError, ValueError):
                self.car_sectors = None
            self._fill_lap_table()
            return
        if text.startswith("!ACK"):
            parts = dict(p.split("=", 1) for p in text.split(",")[2:] if "=" in p)
            self.car_flag = parts.get("flag", self.car_flag)
            self.car_pit = parts.get("pit") == "1"
            try:
                self.car_pit_speed = int(parts.get("pitSpd", self.car_pit_speed))
            except (TypeError, ValueError):
                pass
            self._sync_race_buttons()
        self.status_bar.showMessage(text, 4000)

    def _sync_race_buttons(self):
        """Reflect the car's ACKed state, not our intent."""
        for code, b in self.flag_buttons.items():
            b.setChecked(code == self.car_flag)
        self.pit_btn.setChecked(self.car_pit)
        name = self.FLAG_STYLES.get(self.car_flag, ("?",))[0]
        pit = ""
        if self.car_pit:
            pit = "  |  PIT"
            if self.car_pit_speed:
                pit += " @ %d mph" % self.car_pit_speed
        self.race_status.setText(f"car: {name}{pit}")

    def _build_ui(self):
        pg.setConfigOptions(antialias=True, background="#1e1e1e", foreground="#d0d0d0")

        central = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(central)

        # ---- left: controls -------------------------------------------------
        side = QtWidgets.QVBoxLayout()

        # Connection, at the top of the controls column - this is the first
        # thing anyone does, so it goes first.
        #
        # The Device tab also needs the port, for SD file access, and only one
        # process can hold a serial port. `port_guard` lets whoever owns the
        # other connection veto this one with a reason, rather than letting the
        # open fail with a bare access-denied.
        conn_box = QtWidgets.QGroupBox("Connection")
        form = QtWidgets.QFormLayout(conn_box)
        self.port_combo = QtWidgets.QComboBox()
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.baud_combo.setCurrentText("115200")
        refresh = QtWidgets.QPushButton("Refresh ports")
        refresh.clicked.connect(self._scan_ports)
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connection)
        form.addRow("Port", self.port_combo)
        form.addRow("Baud", self.baud_combo)
        # How often the car puts a frame on the radio. The SD log is 40 Hz
        # whatever this says; a lower rate leaves the link to backfill.
        self.rate_combo = QtWidgets.QComboBox()
        for hz in RADIO_RATES_HZ:
            self.rate_combo.addItem("%d Hz" % hz, hz)
        self.rate_combo.setCurrentIndex(RADIO_RATES_HZ.index(DEFAULT_RADIO_HZ))
        self.rate_combo.setToolTip(
            "Live radio rate. The car logs every channel at 40 Hz to its SD "
            "card regardless; the radio sends every 4th frame at 10 Hz, which "
            "matches the plot redraw and leaves most of the link for "
            "backfilling what was lost behind walls. The car starts at 10 Hz "
            "after a reboot.")
        self.rate_combo.activated.connect(self._rate_chosen)
        form.addRow("Radio rate", self.rate_combo)
        form.addRow(refresh)
        form.addRow(self.connect_btn)
        self.conn_status = QtWidgets.QLabel("not connected")
        self.conn_status.setWordWrap(True)
        self.conn_status.setStyleSheet("color:#909090;")
        form.addRow(self.conn_status)
        side.addWidget(conn_box)
        side.addWidget(self._build_race_control())
        side.addWidget(self._build_lap_control())

        # Channels lives in its OWN column, not stacked in the side panel, so
        # its width can be dragged independently of the controls and of the
        # plots. With 41 channels (23 CSV + the fused_* set) the names are long
        # enough that a fixed 240 px column truncated most of them.
        chan_box = QtWidgets.QGroupBox("Channels")
        chan_layout = QtWidgets.QVBoxLayout(chan_box)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        inner = QtWidgets.QWidget()
        inner_layout = QtWidgets.QVBoxLayout(inner)
        self.channel_boxes = {}
        # Ticked at startup. The raw accel triad was a debugging default from
        # when the IMU was the thing under test; what a session actually opens
        # with now is where the car is and what the filter makes of it - the
        # GPS track, the fused speed, and the three body-frame rates that say
        # how it is cornering. Nothing here is raw counts, so the stacked
        # plots are readable without touching the channel list first.
        default_on = {"latitude", "longitude", "fusedSpeed",
                      "fusedAccLat", "fusedAccLong", "fusedYawRate"}
        colour_idx = 0
        # The car's own lap channels, and the PC's parallel derivation of the
        # two it also computes. Binary-link only, so they are listed after the
        # CSV fields rather than mixed in with them.
        plottable = [(LEGACY_NAMES.get(name, name), kind)
                     for name, kind in FIELDS
                     if kind != "text" and name != X_FIELD]
        plottable += [(name, "float") for name, _u in CAR_FIELDS]
        plottable += [("lapDistOsm", "float"), ("deltaBestOsm", "float")]
        seen = set()
        for name, kind in plottable:
            if name in seen:
                continue                    # one checkbox per channel
            seen.add(name)
            cb = QtWidgets.QCheckBox(un.label(name))
            cb.setChecked(name in default_on)
            colour = PALETTE[colour_idx % len(PALETTE)]
            colour_idx += 1
            cb.setStyleSheet(f"color: {colour};")
            cb.stateChanged.connect(self._rebuild_curves)
            inner_layout.addWidget(cb)
            self.channel_boxes[name] = (cb, colour)
        inner_layout.addStretch()
        scroll.setWidget(inner)
        chan_layout.addWidget(scroll)

        view_box = QtWidgets.QGroupBox("View")
        view_form = QtWidgets.QFormLayout(view_box)
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItems(["Overlay", "Stacked"])
        # Stacked by default: channels have wildly different scales (accel in
        # raw counts, speed in knots, lat/lon in degrees), so overlaying them on
        # one axis makes everything but the largest unreadable.
        self.mode_combo.setCurrentText("Stacked")
        self.mode_combo.currentIndexChanged.connect(self._rebuild_curves)
        view_form.addRow("Layout", self.mode_combo)
        self.follow_cb = QtWidgets.QCheckBox("Follow live edge")
        self.follow_cb.setChecked(True)
        self.window_spin = QtWidgets.QSpinBox()
        self.window_spin.setRange(1, 600)
        self.window_spin.setValue(DEFAULT_WINDOW_S)
        self.window_spin.setSuffix(" s")
        self.ref_combo = QtWidgets.QComboBox()
        self.ref_combo.setToolTip(
            "Overplot a saved reference lap from the Lap Analysis tab")
        self.ref_combo.currentIndexChanged.connect(self._rebuild_curves)
        view_form.addRow(self.follow_cb)
        view_form.addRow("Window", self.window_spin)
        view_form.addRow("Reference", self.ref_combo)
        self.track_combo = QtWidgets.QComboBox()
        self.track_combo.addItem("(no track)", None)
        for _n in lt.Track.available():
            self.track_combo.addItem(_n, _n)
        self.track_combo.currentIndexChanged.connect(self._track_changed)
        view_form.addRow("Track", self.track_combo)
        self.xaxis_combo = QtWidgets.QComboBox()
        self.xaxis_combo.addItems(["Uptime (s)", "Distance into lap (m)"])
        self.xaxis_combo.currentIndexChanged.connect(self._rebuild_curves)
        view_form.addRow("X axis", self.xaxis_combo)
        self.map_raw_cb = QtWidgets.QCheckBox("Map: raw GPS (blue)")
        self.map_raw_cb.setChecked(True)
        self.map_raw_cb.setToolTip("The position exactly as the receiver sent it.")
        self.map_fused_cb = QtWidgets.QCheckBox("Map: fused (amber)")
        self.map_fused_cb.setToolTip(
            "The car's own GPS + IMU position (fusedLat / fusedLon).\n"
            "Blank until the car's estimator has started.")
        for _cb in (self.map_raw_cb, self.map_fused_cb):
            _cb.toggled.connect(self._map_paths_changed)
            view_form.addRow(_cb)
        self.backfill_cb = QtWidgets.QCheckBox("Backfill dropped frames")
        self.backfill_cb.setChecked(True)
        self.backfill_cb.setToolTip(
            "When the link recovers, ask the car to re-send the frames that "
            "were lost. Served from its SD log at the radio rate, paced so "
            "live telemetry keeps priority; at 10 Hz a second of link "
            "recovers about 6 s of driving for a gap in the last 20 s (kept in "
            "the car's RAM, even with logging off) and about 3 s for an older "
            "one (read from its SD log).")
        view_form.addRow(self.backfill_cb)
        self.link_label = QtWidgets.QLabel("link: idle")
        self.link_label.setStyleSheet("color:#909090;")
        view_form.addRow(self.link_label)
        self._scan_references()
        side.addWidget(view_box)

        self.clear_btn = QtWidgets.QPushButton("Clear")
        self.clear_btn.clicked.connect(self._clear)
        side.addWidget(self.clear_btn)

        side.addStretch(1)
        holder = QtWidgets.QWidget()
        holder.setLayout(side)
        # A minimum rather than a fixed width: the splitter below owns the
        # actual sizing, and a fixed width would make the handle do nothing.
        holder.setMinimumWidth(200)
        # Named, because subclasses need to reach this column and finding it
        # by splitter index breaks the moment anything is wrapped around it -
        # which is exactly what the scroll area below does.
        self.controls = holder

        # THE CONTROLS COLUMN SCROLLS, and that is what makes the window
        # resizable at all. Without it the column's minimum height is the sum
        # of every group box in it; a QSplitter passes that minimum up, and a
        # QTabWidget takes the MAXIMUM over its tabs - so the tallest tab sets
        # a floor for the whole window, on every tab. The Rocket Telemetry tab
        # wanted 1173 px where Live Telemetry wanted 809, which put the floor
        # at 1224 px on a desktop with 1112 px of working area: the window
        # could not be made to fit the screen, and no amount of dragging
        # helped because the limit was a minimum, not a size.
        self.controls_scroll = QtWidgets.QScrollArea()
        self.controls_scroll.setWidget(holder)
        self.controls_scroll.setWidgetResizable(True)
        # No frame, so the column looks exactly as it did before.
        self.controls_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        # Vertical scrolling only. A horizontal bar here would be pure noise -
        # the splitter handle is how this column gets wider - but suppressing
        # it means the viewport must be wide enough for the column's own
        # minimum plus the vertical bar, or the content would simply be cut
        # off at the right.
        self.controls_scroll.setHorizontalScrollBarPolicy(
            QtCore.Qt.ScrollBarAlwaysOff)
        _bar = self.style().pixelMetric(QtWidgets.QStyle.PM_ScrollBarExtent)
        self.controls_scroll.setMinimumWidth(holder.minimumWidth() + _bar + 2)

        # ---- right: map + plots, resizable --------------------------------
        # A graphics layout rather than a single PlotWidget, so overlay mode
        # (one PlotItem, many curves) and stacked mode (one PlotItem per
        # channel, X axes linked) share the same construction path.
        self.graph = pg.GraphicsLayoutWidget()
        self.plots = []

        # Render through the GPU when we can. Measured on 6 stacked plots with
        # 6000 samples: 5.2 ms/frame on the GPU vs 65 ms on the CPU, and on the
        # GPU antialiasing costs nothing (identical with it on and off), so the
        # traces get to look good again. Falls back silently to CPU raster -
        # OpenGL is unavailable over some remote-desktop sessions and on broken
        # drivers, and a plotter that won't start is worse than a slow one.
        self.gpu = self._enable_gpu(self.graph)

        plot_splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.map = MapView()
        self._enable_gpu(self.map.widget)
        self._map_paths_changed()
        plot_splitter.addWidget(self.map)
        plot_splitter.addWidget(self.graph)
        plot_splitter.setSizes([420, 780])

        # Lap times, to the right of the traces. The car sends these as whole
        # milliseconds and they are shown to the thousandth, because that is
        # the resolution a driver and an engineer argue about.
        lap_box = QtWidgets.QWidget()
        lap_v = QtWidgets.QVBoxLayout(lap_box)
        lap_v.setContentsMargins(0, 0, 0, 0)
        self.lap_header = QtWidgets.QLabel("<b>Laps</b>")
        # The button goes beside the table it empties rather than in the
        # Controls column, because this tab already has two other buttons
        # labelled "Clear" - the plot history, and the car's reference lap -
        # and what keeps them apart is what each one sits next to.
        head_row = QtWidgets.QHBoxLayout()
        head_row.setContentsMargins(0, 0, 0, 0)
        head_row.addWidget(self.lap_header, 1)
        self.clear_laps_btn = QtWidgets.QPushButton("Clear laps")
        self.clear_laps_btn.setToolTip(
            "Empty the lap table, including the sector times and the best / "
            "theoretical line computed from them.\n"
            "Nothing is sent to the car: it keeps its own lap log, which "
            '"LAPS" replays, and its reference lap is untouched.')
        self.clear_laps_btn.clicked.connect(self._clear_laps)
        # Nothing to clear yet, and a button that does nothing should not look
        # as though it would.
        self.clear_laps_btn.setEnabled(False)
        head_row.addWidget(self.clear_laps_btn, 0)
        lap_v.addLayout(head_row)
        self.lap_table = QtWidgets.QTableWidget(0, 5)
        self.lap_table.setHorizontalHeaderLabels(["Lap", "Time", "S1", "S2", "S3"])
        self.lap_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.lap_table.setSelectionBehavior(
            QtWidgets.QAbstractItemView.SelectRows)
        self.lap_table.verticalHeader().setVisible(False)
        lap_v.addWidget(self.lap_table, 1)
        self.lap_rows = {}          # number -> [lapMs, s1, s2, s3, record]
        self.car_sectors = None     # boundaries in metres, as the car has them

        # Controls | Channels | (map + plots) | Laps, every boundary draggable.
        outer = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        outer.addWidget(self.controls_scroll)
        outer.addWidget(chan_box)
        outer.addWidget(plot_splitter)
        outer.addWidget(lap_box)
        # Only the plot pane grows when the window is resized; the side columns
        # keep whatever width they have been dragged to.
        outer.setStretchFactor(0, 0)
        outer.setStretchFactor(1, 0)
        outer.setStretchFactor(2, 1)
        outer.setStretchFactor(3, 0)
        # The controls pane is a little wider than before to leave room for
        # its scrollbar when one appears, so the boxes do not reflow the
        # moment the window gets short.
        outer.setSizes([230, 190, 1080, 300])
        outer.setChildrenCollapsible(False)
        layout.addWidget(outer, 1)

        self._map_bounds = None      # last bounds we loaded tiles for
        self._map_last_update = 0.0

        self.setCentralWidget(central)
        self.status_bar = self.statusBar()
        self.status_bar.showMessage("Not connected")

        self._rebuild_curves()

    def _scan_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem(f"{p.device}  ({p.description})", p.device)
        if current:
            idx = self.port_combo.findText(current)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    def _selected_port(self):
        data = self.port_combo.currentData()
        if data:
            return data
        txt = self.port_combo.currentText()
        return txt.split()[0] if txt else ""

    def _toggle_connection(self):
        if self.is_connected():
            self.disconnect_from()
            self._sync_conn_ui()
            return
        # Ask whoever else might hold the port before trying to open it.
        reason = self.port_guard() if self.port_guard else None
        if reason:
            self.conn_status.setText(reason)
            return
        self.connect_to(self._selected_port(), self.baud_combo.currentText())
        self._sync_conn_ui()

    def _sync_conn_ui(self):
        on = self.is_connected()
        self.connect_btn.setText("Disconnect" if on else "Connect")
        if on:
            self.conn_status.setText("streaming on %s" % self._selected_port())
        elif self.conn_status.text().startswith(("could not", "the Device tab")):
            pass                       # keep the explanation that is showing
        else:
            self.conn_status.setText("not connected")
        if self.conn_changed:
            self.conn_changed()

    def is_connected(self):
        return bool(self.reader and self.reader.isRunning())

    def connect_to(self, port, baud=115200):
        """Open the telemetry stream. Driven by the Device tab.

        Returns False if it could not start, so the caller can leave its own
        button un-latched rather than claiming a connection it has not got.
        """
        if self.is_connected():
            return True
        if not port:
            self.status_bar.showMessage("No serial port selected")
            return False
        # Hand the new reader the last sequence number the previous one saw,
        # so a few seconds spent disconnected is backfilled exactly like a few
        # seconds spent out of RF range. The data arrays are not cleared on
        # disconnect, so the recovered frames land where they belong.
        self.reader = SerialReader(port, int(baud), resume_seq=self._last_seq_seen)
        self.reader.row_ready.connect(self._on_row)
        self.reader.status.connect(self.status_bar.showMessage)
        self.reader.notice.connect(self._on_notice)
        self.reader.backfill_row.connect(self._on_backfill_row)
        self.reader.opened.connect(self._on_port_opened)
        self.reader.radio_channels.connect(self._on_radio_channels)
        self.reader.start()
        # The car's track table, logging state and best lap, once the port is
        # up. Delayed because the reader thread has to be reading before the
        # replies arrive, or they land in the bytes discarded at open.
        QtCore.QTimer.singleShot(1200, self._request_track_table)
        return True

    def _on_port_opened(self, ok):
        """Reflect a failed open, and tell whoever asked."""
        """Tear down a reader whose port never opened, and tell whoever asked.

        Without this the only sign was a status-bar line scrolling past, while
        the Device tab's button sat latched as though connected.
        """
        if ok:
            return
        if self.reader:
            self.reader.stop()
            self.reader = None
        self.conn_status.setText(
            "could not open %s - is it already in use?"
            % (self._selected_port() or "port"))
        self._sync_conn_ui()
        self.port_failed.emit()

    def disconnect_from(self):
        if self.reader:
            # Remember where the stream had got to before letting the reader go.
            if self.reader.last_seq is not None:
                self._last_seq_seen = self.reader.last_seq
            self.reader.stop()
            self.reader = None
        self._gps_silent_at = None
        self._show_gps(None)
        self.car_logging = None
        self._sync_log_button()

    def _on_row(self, row):
        # Prefer the firmware's uptime for the X axis; fall back to wall clock
        # so the plot still works if that field is missing.
        if X_FIELD in row:
            x = row[X_FIELD]
        else:
            if self.start_time is None:
                self.start_time = time.time()
            x = time.time() - self.start_time

        if self.count >= CAPACITY:
            # Keep the newest MAX_POINTS. One memmove per MAX_POINTS samples,
            # so the amortised cost is negligible.
            for arr in self.data.values():
                arr[:MAX_POINTS] = arr[-MAX_POINTS:]
                arr[MAX_POINTS:] = np.nan
            self.count = MAX_POINTS

        i = self.count
        for name in self.names:
            self.data[name][i] = row.get(name, np.nan)
        if self.projector is not None:
            lat = row.get("latitude", np.nan)
            lon = row.get("longitude", np.nan)
            # A no-fix sample must not be projected; the firmware now sends
            # fixQual so this no longer has to be inferred from position.
            if row.get("fixQual", 1) == 0:
                lat = lon = np.nan
            dist = self.projector.update(lat, lon)
            self.data["lapDistOsm"][i] = dist
            self.data["deltaBestOsm"][i] = self._delta_now(row, dist, x)
        self.data[X_FIELD][i] = x
        self.count += 1
        self.rows_received += 1
        self._show_gps(row)

    def _style_curve(self, curve):
        # Draw far fewer points than we hold: peak downsampling keeps spikes
        # visible, clipToView skips anything outside the visible X range.
        curve.setDownsampling(auto=True, method="peak")
        curve.setClipToView(True)

    # Curves are created with antialias=self.gpu on purpose - do not force it on.
    # Antialiasing a pen WIDER THAN 1 px takes Qt's CPU raster engine off its
    # fast polyline path, and the cost is per-pixel, so it does not shrink with
    # downsampling: 6 stacked plots measured 427 ms/frame (2.3 fps) with it and
    # 65 ms (15 fps) without - identical at 1k samples and at 12k, which is what
    # proves it is fill cost, not data volume. A cosmetic pen does not help.
    # The OpenGL viewport makes the whole question moot at 5.2 ms/frame (191
    # fps) with antialiasing ON, so we switch it back on when the GPU is live
    # and leave it off on the raster fallback.

    def reload_tracks(self):
        """Rebuild the View track list after the Track Editor changed it.

        This is the VIEW selector - local centreline names. The car's own
        table belongs to `car_track_combo` and `_fill_track_combo()` rebuilds
        that one; the two were the same attribute once, which is how
        connecting to the car used to empty this list.

        Returns the name it LOST, or None. A selection whose venue has been
        deleted falls back to "(no track)" and drops the projector with it,
        rather than leave one alive for a file that can no longer be loaded -
        and losing it is why "Distance into lap" would quietly stop working,
        so the caller is told.
        """
        was = self.track_combo.currentData()
        self.track_combo.blockSignals(True)
        self.track_combo.clear()
        self.track_combo.addItem("(no track)", None)
        for _n in lt.Track.available():
            self.track_combo.addItem(_n, _n)
        i = self.track_combo.findData(was) if was else 0
        self.track_combo.setCurrentIndex(max(0, i))
        self.track_combo.blockSignals(False)
        if was and i < 0:
            self._track_changed()
            return was
        return None

    def _track_changed(self):
        """Load the chosen centreline and start projecting incoming fixes."""
        name = self.track_combo.currentData()
        if not name:
            self.track = None
            self.projector = None
        else:
            try:
                self.track = lt.Track.load(name)
                self.projector = lt.LiveProjector(self.track)
            except Exception as exc:
                self.track = None
                self.projector = None
                self.status_bar.showMessage(f"Could not load track: {exc}", 8000)
        self._rebuild_curves()

    def _x_label(self):
        if self._x_channel() == X_FIELD:
            return (X_FIELD, "s")
        # Say that the history has been cut back, because otherwise a trace
        # vanishing at every start/finish line reads as a dropped link.
        return (("distance into lap - this lap only"
                 if self._lap_window_only() else "distance into lap"), "m")

    def _lap_window_only(self):
        """Plot only the lap being driven, against the reference lap.

        Both halves of the condition are the user's own selection, so no extra
        control: a DISTANCE axis means every lap is drawn on top of every other
        one at the same X, and a REFERENCE means there is something to compare
        a single lap against. Overplotting four laps of a 20-channel session is
        a scribble; two traces, same axis, same places on the track, is the
        comparison the reference exists for.
        """
        return (self._x_channel() != X_FIELD
                and bool(self.ref_combo.currentData()))

    def _lap_window_start(self):
        """Index where the current lap begins, 0 if that is not known.

        Read back out of the buffer rather than remembered as the rows arrive,
        which costs one vectorised pass over at most CAPACITY floats per frame
        and in exchange cannot go stale: the buffer is trimmed when it fills,
        re-sorted after a backfill and cleared by the Clear button, and an
        index held across any of those would point at the wrong lap.

        The car's lap COUNTER is the boundary wherever it moves - see
        _delta_now for why a counter beats watching a distance wrap, and it
        holds doubly here: a GPS glitch near the line would throw a whole lap
        of history off the screen rather than spoil one delta sample.

        But the PC-projection branch exists precisely BECAUSE the car has not
        identified the venue, and its counter then sits at whatever it was for
        ever. There the X channel wrapping is the only boundary there is - a
        FALLBACK, though, not a second opinion: wherever the counter is
        actually counting it decides alone, so one wild distance sample (a
        replayed frame carrying a stale lapDist, a projection that jumped a
        leg) cannot throw a lap of history off the screen.
        """
        n = self.count
        if n == 0:
            return 0
        lap = self.data["lapCount"][:n]
        at = np.nonzero(np.isfinite(lap))[0]
        seen = lap[at]
        if at.size and seen.min() != seen.max():   # it is counting
            changed = at[lap[at] != lap[at[-1]]]
            return int(changed[-1]) + 1

        # A wrap is a big step BACKWARDS along the track. Half a lap, so no
        # ordinary braking zone or projection wobble can look like one; a step
        # across a dropout is NaN and compares false, which is the safe way
        # round - a missed boundary shows one lap too many for a lap, while an
        # invented one deletes the trace being watched.
        x = self.data[self._x_channel()][:n]
        extent = self._lap_x_extent()
        if extent is None:
            fin = x[np.isfinite(x)]
            extent = float(fin.max()) if fin.size else 0.0
        if extent > 0.0:
            with np.errstate(invalid="ignore"):
                back = np.nonzero(np.diff(x) < -0.5 * extent)[0]
            if back.size:
                return int(back[-1]) + 1
        return 0

    def _lap_x_extent(self):
        """How far a whole lap runs in metres, for the X range, or None.

        A fixed range matters far more here than on a time axis: a lap window
        auto-ranged to the 40 m driven so far would rescale on every frame and
        squash the reference ghost off the right-hand edge, which is the one
        thing on screen that does not move.
        """
        if self.track is not None:
            return float(self.track.length)
        ref = self._reference_curve()
        if ref is not None and ref[0].size:
            return float(ref[0][-1])          # the reference lap's own length
        return None

    def _x_channel(self):
        """Which column the plots use for X.

        The car's own lap distance is preferred when it has identified a track,
        since it needs no centreline and keeps working at a venue nobody has
        fetched from OSM. The PC's projection is the fallback.
        """
        if self.xaxis_combo.currentIndex() != 1:
            return X_FIELD
        if self._car_has_track():
            return "lapDist"
        if self.projector is not None:
            return "lapDistOsm"
        return X_FIELD

    def _car_has_track(self):
        """True once the car reports a track - 255/NaN means it has none."""
        if self.count == 0:
            return False
        tid = self.data["trackId"][:self.count]
        tid = tid[np.isfinite(tid)]
        return bool(tid.size and tid[-1] != 255)

    def _delta_channel(self):
        """Whose delta-to-best to plot: the car's if it has one."""
        return "deltaBest" if self._car_has_track() else "deltaBestOsm"

    def _scan_references(self):
        """List reference laps saved from the Lap Analysis tab."""

        self.references = {}
        self.ref_combo.blockSignals(True)
        self.ref_combo.clear()
        self.ref_combo.addItem("(none)", None)
        for f, full in sorted(paths.list_names("reference_laps", ".json").items()):
                try:
                    with open(full) as fh:
                        ref = json.load(fh)
                except Exception:
                    continue
                self.references[ref.get("name", f[:-5])] = ref
                self.ref_combo.addItem(
                    "%s  (%s)" % (ref.get("name", f[:-5]),
                                  format_lap(ref.get("lap_time_s"))),
                    ref.get("name", f[:-5]))
        self.ref_combo.blockSignals(False)

    def _reference_series(self, channel):
        """The reference lap's values for one channel, as (elapsed_s, values).

        Plotted against elapsed time into the lap, because the live plots run on
        a time axis - the car is not projected onto a centreline live. It is
        drawn from the start of the window, so it is a shape to compare against
        rather than a synchronised ghost.
        """
        key = self.ref_combo.currentData()
        if not key:
            return None
        ref = self.references.get(key)
        if not ref or channel not in ref.get("channels", {}):
            return None
        return (np.asarray(ref["elapsed_s"], float),
                np.asarray(ref["channels"][channel], float))

    def _rebuild_curves(self):
        self.graph.clear()
        self.curves = {}
        self.plots = []

        selected = [(name, colour) for name, (cb, colour)
                    in self.channel_boxes.items() if cb.isChecked()]
        if not selected:
            return

        stacked = self.mode_combo.currentText() == "Stacked"

        # Delta goes at the TOP here, not the bottom as in Lap Analysis: live,
        # it is the number being watched, so it should not be the thing you
        # scroll to find.
        delta_row = 0
        if stacked and self._show_live_delta():
            dch = self._delta_channel()
            pd_ = un.plain_axes(self.graph.addPlot(row=0, col=0))
            pd_.showGrid(x=True, y=True, alpha=0.25)
            # Name the source. The two deltas can legitimately disagree, and a
            # plot labelled just "delta" would hide which one is on screen.
            pd_.setLabel("left", "delta to best (car)" if dch == "deltaBest"
                                 else "delta to best (PC)", units="s")
            pd_.getAxis("bottom").setStyle(showValues=False)
            pd_.addLine(y=0, pen=pg.mkPen("#808080", style=QtCore.Qt.DashLine))
            self.curves[dch] = pd_.plot(
                [], [], pen=pg.mkPen("#FFD54F", width=2),
                connect="finite", antialias=self.gpu)
            self._style_curve(self.curves[dch])
            self.plots.append(pd_)
            delta_row = 1

        if stacked:
            for row, (name, colour) in enumerate(selected):
                p = un.plain_axes(
                    self.graph.addPlot(row=row + delta_row, col=0))
                p.showGrid(x=True, y=True, alpha=0.25)
                p.setLabel("left", un.axis_label(name),
                           units=un.unit(name))
                if self.plots:
                    p.setXLink(self.plots[0])          # pan/zoom together
                # Only the bottom plot needs the time axis labelled
                if row == len(selected) - 1:
                    p.setLabel("bottom", *self._x_label())
                else:
                    p.getAxis("bottom").setStyle(showValues=False)
                curve = p.plot([], [], pen=pg.mkPen(colour, width=2),
                               connect="finite", antialias=self.gpu)
                self._style_curve(curve)
                self.curves[name] = curve
                self._plot_reference(p, name, colour)
                self.plots.append(p)
        else:
            p = un.plain_axes(self.graph.addPlot(row=0, col=0))
            p.showGrid(x=True, y=True, alpha=0.25)
            p.setLabel("bottom", *self._x_label())
            p.addLegend(offset=(-10, 10))
            for name, colour in selected:
                curve = p.plot([], [], pen=pg.mkPen(colour, width=2),
                               name=un.label(name), connect="finite",
                               antialias=self.gpu)
                self._style_curve(curve)
                self.curves[name] = curve
                self._plot_reference(p, name, colour)
            self.plots.append(p)

    def _on_backfill_row(self, row):
        """Merge a replayed frame into the live buffers.

        Stored in arrival order like any other sample, then the buffer is
        re-sorted by the X channel before the next redraw - a replayed frame is
        older than what surrounds it, and plotting it in arrival order would
        draw a line jumping back and forth across the chart.
        """
        self._on_row(row)
        self._needs_sort = True

    def _sort_by_x(self):
        """Put the buffer back in TIME order after a backfill.

        By uptime and not by the selected X channel, even though the symptom is
        a line drawn across the plot. A replayed frame is OLD, so time order is
        what was disturbed and what fixes it - and it fixes the distance axis
        too, since distance within one lap rises with time. Sorting by distance
        instead would interleave the laps, which drew the right picture only
        because each lap's trace sat on top of the others anyway; with one lap
        on screen it would mix samples from four different laps into the
        window and scramble the lap counter the boundary is read from.
        """
        n = self.count
        if n < 2:
            return
        xcol = self.data[X_FIELD][:n]
        order = np.argsort(xcol, kind="stable")
        if np.array_equal(order, np.arange(n)):
            return                      # already ordered, nothing to pay for
        for name, col in self.data.items():
            col[:n] = col[:n][order]

    def _service_backfill(self):
        """Ask the car for the newest gap, when there is spare link capacity.

        One request at a time: the car serves them slowly on purpose, and
        queueing more would only compete with live telemetry for the same
        bandwidth that is already the limiting factor.
        """
        if not (self.backfill_cb.isChecked() and self.reader
                and self.reader.isRunning()):
            return
        now = time.time()
        if self._fill_busy and now < self._fill_until:
            return
        gap = self.reader.newest_gap()
        if gap is None:
            self._fill_busy = False
            self._fill_tries = 0
            return
        # Asked even with logging off: the car keeps its last ~20 s of radio
        # frames in RAM and serves a recent gap from there. An older one it
        # refuses with "!ERR,no log to backfill from", which _on_notice turns
        # into a message and a dropped gap.
        self._fill_problem = None
        a, b, s = gap
        # A gap the car answered three times without filling is one it cannot
        # serve - logging was off, or it is older than its index. Without this
        # that gap would be asked for forever and block every other one.
        if a == self._fill_last_a:
            self._fill_tries += 1
        else:
            self._fill_last_a, self._fill_tries = a, 0
        if self._fill_tries >= 3:
            self.reader.drop_gap(a)
            self._fill_tries = 0
            self.status_bar.showMessage(
                "frames from %d could not be backfilled - skipped" % a, 6000)
            return
        # The car answers !FILLEND when it is done, which clears _fill_busy;
        # the timeout only covers that line being lost. 15 frames/s is under
        # half the ~33 measured from the card (RAM is faster), so a weak link
        # that slows it is not cut short.
        n = SerialReader._multiples(a, b, s)
        self._fill_until = now + n / 15.0 + 5.0
        self._fill_busy = True
        self.reader.send("FILL %d %d %d\n" % (a, b, s))
        self.status_bar.showMessage("backfilling %d frames from %d" % (n, a),
                                    4000)

    def _delta_now(self, row, dist, uptime):
        """Seconds up or down on the reference lap, at this point on the track.

        Timed from the start of the CURRENT lap, which is why the car's own lap
        counter is used to find it: watching `lapDist` wrap would also fire on a
        GPS glitch near the start/finish line, and would start the clock at
        whatever sample happened to land first.
        """
        lap = row.get("lapCount")
        if lap is not None and lap != self._last_lap_count:
            first_sight = self._last_lap_count is None
            self._last_lap_count = lap
            # Only start the clock on a real crossing. Starting it at the first
            # sample instead would time the partial lap we happened to join
            # part-way through, so the delta would read tens of seconds slow for
            # the whole of the first lap - exactly when someone glances at it.
            if not first_sight:
                self._lap_start_t = uptime
        ref = self._reference_curve()
        if ref is None or self._lap_start_t is None or not np.isfinite(dist):
            return np.nan
        rd, rt = ref
        if dist < rd[0] or dist > rd[-1]:
            return np.nan
        return (uptime - self._lap_start_t) - float(np.interp(dist, rd, rt))

    def _reference_curve(self):
        """(distance_m, elapsed_s) of the selected reference lap, or None."""
        key = self.ref_combo.currentData()
        if not key:
            return None
        ref = self.references.get(key)
        if not ref or not ref.get("distance_m"):
            return None
        return (np.asarray(ref["distance_m"], float),
                np.asarray(ref["elapsed_s"], float))

    def _show_live_delta(self):
        """Delta is only meaningful on a distance axis, against some reference.

        Either side can supply one: the car compares against its own best lap
        (no PC involvement, and it is what the HUD shows), or the PC compares
        against a lap saved from Lap Analysis. Needing both would mean no delta
        at a track whose centreline has never been fetched.
        """
        if self._x_channel() == X_FIELD:
            return False
        if self._car_has_track() and self._car_best_lap() > 0.0:
            return True
        return self._reference_curve() is not None

    def _car_best_lap(self):
        """The car's own best lap in seconds, 0 if it has not set one."""
        if self.count == 0:
            return 0.0
        b = self.data["bestLap"][:self.count]
        b = b[np.isfinite(b)]
        return float(b[-1]) if b.size else 0.0

    def _plot_reference(self, plot_item, channel, colour):
        """Dashed ghost of the saved reference lap, if one is selected."""
        series = self._reference_series(channel)
        if series is None:
            return
        xs_time, ys = series
        key = self.ref_combo.currentData()
        ref = self.references.get(key, {})
        if self._x_channel() != X_FIELD and ref.get("distance_m"):
            # On a distance axis the ghost lines up properly - same lap, same
            # place on the track - which is what makes it comparable rather
            # than merely similar-shaped.
            xs = np.asarray(ref["distance_m"], float)
        else:
            xs = xs_time
        pen = pg.mkPen(colour, width=1, style=QtCore.Qt.DashLine)
        # Same display units as the live trace it is being compared against -
        # a ghost in different units is worse than no ghost at all.
        plot_item.plot(xs, un.convert(channel, ys), pen=pen, connect="finite",
                       antialias=False)

    def _refresh_plot(self):
        if self._needs_sort:
            self._sort_by_x()
            self._needs_sort = False
        self._service_backfill()
        if self.count == 0:
            return
        n = self.count
        xfull = self.data[self._x_channel()][:n]   # a view, not a copy

        # Hand pyqtgraph only what is actually visible. X is monotonic (uptime),
        # so searchsorted finds the window in O(log n) and the per-frame cost
        # becomes proportional to the window, not to how long you've been
        # recording. Without this, 150s of 40Hz data means 6000 points per curve
        # per frame even when only 30s is on screen.
        lo = 0
        on_distance = self._x_channel() != X_FIELD
        if on_distance and self._lap_window_only():
            lo = self._lap_window_start()
        if self.follow_cb.isChecked() and not on_distance:
            span = float(self.window_spin.value())
            lo = int(np.searchsorted(xfull, xfull[-1] - span, side="left"))
            lo = max(0, lo - 1)               # keep one point off-screen either
        x = xfull[lo:n]                       # side so lines reach the edge
        for name, curve in self.curves.items():
            # Display units, decided once in units.py. This is the line that
            # stopped fused_speed (m/s) looking like a broken estimator next to
            # speedMph (mph) - they differ by 2.2369 and nothing else.
            curve.setData(x, un.convert(name, self.data[name][lo:n]))

        self._refresh_map(n)

        if on_distance and self.plots:
            # Whole lap in view; s wraps at the start/finish line. The track's
            # own length when a centreline is loaded, otherwise the reference
            # lap's - and failing both, the data, because leaving the range
            # alone left it on the uptime window (e.g. 1180-1380 s) over data
            # spanning 0-675 m, which draws a blank plot.
            full = self._lap_x_extent()
            if full:
                self.plots[0].setXRange(0.0, full, padding=0.02)
            else:
                fin = x[np.isfinite(x)]
                if fin.size:
                    self.plots[0].setXRange(float(fin.min()), float(fin.max()),
                                            padding=0.02)
        elif self.follow_cb.isChecked() and self.plots:
            span = float(self.window_spin.value())
            right = x[-1]
            # Stacked plots are X-linked, so setting the first moves them all
            self.plots[0].setXRange(right - span, right, padding=0)

        now = time.time()
        if now - self._last_rate_check >= 1.0:
            rate = (self.rows_received - self._rows_at_last_check) / (now - self._last_rate_check)
            self._rows_at_last_check = self.rows_received
            self._last_rate_check = now
            if self.reader:
                got, missed, loss, gaps = self.reader.link_stats()
                self.link_label.setText(
                    "link: %d rx, %d lost (%.2f%%), %d gap%s, radio %g Hz"
                    % (got, missed, loss, gaps, "" if gaps == 1 else "s",
                       CAR_TICK_HZ / max(1, self.reader.stride))
                    + ("\n" + self._fill_problem if self._fill_problem else ""))
                skipped = self.reader.parse_failures
                self.status_bar.showMessage(
                    f"{self.rows_received} rows   {rate:.1f} rows/s   "
                    f"{skipped} non-telemetry lines skipped")

    def _map_paths_changed(self, *_):
        self.map.show_paths(self.map_raw_cb.isChecked(),
                            self.map_fused_cb.isChecked())

    def _refresh_map(self, n):
        """Update the map's paths, and (re)load tiles when the area changes.

        Throttled to 2Hz: the trace is cheap but tile placement is not, and the
        map only needs to keep up with GPS, which updates at ~1Hz anyway.
        """
        now = time.time()
        if now - self._map_last_update < 0.5:
            return
        self._map_last_update = now

        # Before the raw path's early return: the fused estimate can carry on
        # through a GPS dropout. 0,0 is what the car sends with no estimate.
        flat, flon = self.data["fusedLat"][:n], self.data["fusedLon"][:n]
        ok = np.isfinite(flat) & np.isfinite(flon) & (flat != 0) & (flon != 0)
        self.map.set_fused(flat[ok], flon[ok])

        lats = self.data["latitude"][:n]
        lons = self.data["longitude"][:n]
        good = np.isfinite(lats) & np.isfinite(lons) & (lats != 0) & (lons != 0)
        if not good.any():
            return
        lats = lats[good]
        lons = lons[good]

        self.map.set_track(lats, lons)

        # Frame the track once, on the first fix. After that the user owns the
        # view - tiles reload from the view range itself, so panning and zooming
        # pulls in finer imagery.
        if self._map_bounds is None:
            self._map_bounds = True
            self.map.frame_track()

    def _clear(self):
        for arr in self.data.values():
            arr[:] = np.nan
        self.count = 0
        self.rows_received = 0
        self.start_time = None
        # The lap clock was measured from samples that are now gone. None
        # rather than the current uptime, so the next crossing starts it
        # instead of the partial lap we are in the middle of - see _delta_now.
        self._lap_start_t = None
        self._last_lap_count = None
        for curve in self.curves.values():
            curve.setData([], [])

    def closeEvent(self, event):
        if self.reader:
            self.reader.stop()
        event.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)

    # One window, three tabs - no startup mode dialog. Switching between live
    # running, the card and analysis is a normal thing to do mid-session, and a
    # modal choice at launch turned that into a restart.
    from analysis import AnalysisWindow

    win = AnalysisWindow()
    if "--analysis" in sys.argv:
        win.tabs.setCurrentIndex(2)
    elif "--sd" in sys.argv:
        win.tabs.setCurrentIndex(1)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
