# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Mode chooser, SD card file manager, and post-session lap analysis.

Three pieces:
  ModeDialog    - the entry page: live telemetry, or SD / lap analysis
  SdBrowser     - file management on the car's SD card over the radio link.
                  Browse, rename, delete, make and remove folders, move.
                  Deliberately NO downloading: the link sustains ~3.5 kB/s, so a
                  real session log would take hours. Use a card reader.
  LapAnalysis   - open a log, project it onto a track centreline, and report lap
                  and sector times, deltas and traces versus distance.
"""

import json
import os
import re
import time

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets

import filters as flt
import laptiming as lt
import phone_log
import serialport
import units as un

import paths

# Saved laps are written at runtime, so they always go to the user's directory -
# the install folder may well be read-only.
REFERENCE_DIR = paths.write_dir("reference_laps")
# The ghost is deliberately NOT from PALETTE: the palette colours mean "a lap
# out of this log", and the reference is not one of those. Pale grey dashed
# reads as "the thing being compared against" on every row at a glance.
REF_COLOUR = "#E6E6E6"

# Decimal places a saved reference stores, by display unit. 4 is plenty for
# mph, g and seconds and is badly wrong for degrees: 0.0001 deg is 11.1 m of
# latitude, so rounding a racing line to 4 dp quantises it onto an 11 m grid
# and the map draws a staircase. 7 dp is 1.1 cm, finer than the receiver, and
# the convention for decimal degrees. Anything not listed keeps 4.
REF_DECIMALS = {"deg": 7}
REF_DECIMALS_DEFAULT = 4


def ref_decimals(name):
    """How many decimals channel `name` is worth storing to."""
    return REF_DECIMALS.get(un.unit(name), REF_DECIMALS_DEFAULT)
from mapview import MapView, lonlat_to_meters, lonlat_to_meters_array
from telemetry_gui import (load_log, parse_line, log_columns, GENERIC,
                           PALETTE)
import fusion_full as ff


def anchor_moved_m(ref, track):
    """How far the track's s=0 has moved since `ref` was saved, in metres.

    None when the reference predates the check or is for another track - an
    unknown distance is not the same as a small one, and saying "0 m" would be
    a lie the caller cannot see through.
    """
    if track is None or ref.get("anchor_lat") is None:
        return None
    if ref.get("track") != getattr(track, "name", None):
        return None
    import math
    dlat = float(track.lat[0]) - float(ref["anchor_lat"])
    dlon = float(track.lon[0]) - float(ref["anchor_lon"])
    mlat = 111320.0
    mlon = 111320.0 * math.cos(math.radians(float(track.lat[0])))
    return math.hypot(dlat * mlat, dlon * mlon)


def signed_delta(d):
    """A delta for the table: signed, but never a signed zero.

    Anything inside half a millisecond is the same time - the saved lap time is
    rounded to a millisecond on its way to the file, so comparing it against
    the lap it came from otherwise produces "-0.000" and a minus sign means
    faster.
    """
    return "0.000" if abs(d) < 0.0005 else "%+.3f" % d


def load_reference(path):
    """Read one saved reference lap, or None if it cannot be compared against.

    A file is only usable if it carries the DISTANCE grid. Two laps line up by
    distance into the lap and by nothing else, so a reference without
    `distance_m` is not a reference - it is a time series that happens to be
    about the same length, and overlaying it would invent an alignment.

    Missing descriptive fields are filled in rather than rejected: an older
    file with no `lap_time_s` still has `elapsed_s`, whose last value IS the
    lap time.
    """
    try:
        with open(path) as fh:
            ref = json.load(fh)
    except Exception:
        return None
    if not isinstance(ref, dict):
        return None
    dist = ref.get("distance_m")
    elap = ref.get("elapsed_s")
    if not dist or not elap or len(dist) != len(elap) or len(dist) < 3:
        return None
    ref.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    ref.setdefault("track", "?")
    ref.setdefault("channels", {})
    if not np.isfinite(ref.get("lap_time_s") or np.nan):
        ref["lap_time_s"] = float(elap[-1])
    ref["path"] = path
    return ref


# The whole log's path on the map. A colour no lap uses, and thin, so it sits
# behind the laps rather than competing with them.
LOG_PATH_COLOUR = "#9FE8F5"
LOG_PATH_STEP_M = 1.0           # smallest move worth another point
LOG_PATH_MAX_POINTS = 20000
LOG_PATH_GAP_S = 2.0            # no fix for longer than this breaks the line


def whole_log_path(t, data):
    """The log's GPS path as Web Mercator (xs, ys), or None without fixes.

    Needs no track and no laps. Samples without a fix are left out, and a gap
    of more than LOG_PATH_GAP_S breaks the line (a NaN point) instead of
    drawing a straight road the car never drove. Points closer together than
    LOG_PATH_STEP_M are dropped: a log parked for hours is a million rows at
    one spot, and drawing them all would stall every pan of the map.
    """
    lat, lon = data.get("latitude"), data.get("longitude")
    if lat is None or lon is None:
        return None
    ok = (np.isfinite(t) & np.isfinite(lat) & np.isfinite(lon)
          & (lat != 0) & (lon != 0))
    fix = data.get("fixQual")
    # Believed only if it ever reports a fix: logs from before 2026-10-02 are one
    # column out of step there (see FIELDS), and read 0 all the way through.
    if fix is not None and np.any(fix >= 1):
        ok &= ~(fix == 0)
    k = np.flatnonzero(ok)
    if len(k) < 2:
        return None
    xs, ys = lonlat_to_meters_array(lon[k], lat[k])
    # Where the line must break, by time between fixes, before any thinning.
    breaks = np.cumsum(np.r_[False, np.diff(t[k]) > LOG_PATH_GAP_S])
    # Mercator metres are stretched by 1/cos(latitude).
    cell = LOG_PATH_STEP_M / np.cos(np.radians(float(np.median(lat[k]))))
    cx, cy = np.floor(xs / cell), np.floor(ys / cell)
    keep = np.r_[True, (np.diff(cx) != 0) | (np.diff(cy) != 0)
                 | (np.diff(breaks) != 0)]
    keep[-1] = True
    j = np.flatnonzero(keep)
    if len(j) > LOG_PATH_MAX_POINTS:
        j = j[np.linspace(0, len(j) - 1, LOG_PATH_MAX_POINTS).astype(int)]
    at = np.flatnonzero(np.diff(breaks[j])) + 1
    return np.insert(xs[j], at, np.nan), np.insert(ys[j], at, np.nan)


class _RefCombo(QtWidgets.QComboBox):
    """A picker that re-reads the directory every time it is opened.

    Reference laps are written by this very tab, so the normal sequence is
    save one and then compare against it. A list built once at construction
    would never contain the lap just saved, and "it is not in the dropdown"
    would be blamed on the save.
    """

    def __init__(self, refresh, parent=None):
        super().__init__(parent)
        self._refresh = refresh

    def showPopup(self):
        self._refresh()
        super().showPopup()


# --------------------------------------------------------------- entry page ---
class ModeDialog(QtWidgets.QDialog):
    """Asks which job the user is here to do."""

    LIVE, ANALYSIS = 1, 2

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("tsl_daq telemetry")
        self.choice = None
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(14)
        v.setContentsMargins(28, 24, 28, 24)

        title = QtWidgets.QLabel("tsl_daq")
        f = title.font()
        f.setPointSize(f.pointSize() + 10)
        f.setBold(True)
        title.setFont(f)
        title.setAlignment(QtCore.Qt.AlignCenter)
        v.addWidget(title)

        for text, sub, mode in (
            ("Live Telemetry", "Stream from the car: plots, map, race control",
             self.LIVE),
            ("SD Card / Lap Analysis",
             "Manage files on the car's card, and analyse a saved session",
             self.ANALYSIS),
        ):
            b = QtWidgets.QPushButton(f"{text}\n{sub}")
            b.setMinimumHeight(74)
            b.setStyleSheet("QPushButton{text-align:left;padding:10px 16px;}")
            b.clicked.connect(lambda _=False, m=mode: self._pick(m))
            v.addWidget(b)

        self.resize(460, 240)

    def _pick(self, mode):
        self.choice = mode
        self.accept()


# ------------------------------------------------- SD commands off the GUI thread ---
# Measured on this radio link, not nominal: the block protocol sustains about
# this once acknowledgement and CRC are paid for. Only used for the ESTIMATE -
# the transfer reports its own real rate as it goes.
#
# 2026-11-01, against the car: TLM001.CSV, 107,774 bytes in 45.9 s = 2,347 B/s
# overall, 2,374 B/s across blocks 10..106. Steady state matches the overall
# figure, so the handshake is not what costs it - the ceiling is the radio's
# air rate, well under what 115200 baud could carry. The earlier 3500 made
# every estimate a third too cheap, which is the wrong direction to be wrong
# in when the dialog exists to warn you off a 30-hour transfer.
XFER_RATE_BPS = 2400

# The Device tab's connection serves the SD card browser AND the Radios panel
# (read, configure, channel scan), so it is named for both.
CONNECT_LABEL = "Connect: SD card + radios"
DISCONNECT_LABEL = "Disconnect: SD card + radios"

# One text reply from the car, found ANYWHERE in the byte stream.
#
# Binary telemetry frames share this wire and a frame payload may contain any
# byte, 0x0A and 0x0D included, so replies cannot be read a line at a time -
# see _run_one. The trailing [\r\n] is load-bearing: a reply still arriving at
# the end of a read is then not matched until it is complete, rather than being
# parsed with its last field cut off.
RE_REPLY = re.compile(rb"![A-Z]+[^\r\n]*[\r\n]")


def _duration(secs):
    """Seconds as something a person can act on, not 7412.4."""
    secs = int(round(secs))
    if secs < 1:
        return "less than a second"
    if secs < 60:
        return "about %d second%s" % (secs, "" if secs == 1 else "s")
    if secs < 3600:
        m, s = divmod(secs, 60)
        return "about %d minute%s" % (m, "" if m == 1 else "s") + (
            " %d s" % s if m < 5 and s else "")
    h, rem = divmod(secs, 3600)
    m = rem // 60
    return "about %d hour%s%s" % (h, "" if h == 1 else "s",
                                  " %d min" % m if m else "")


class SdWorker(QtCore.QThread):
    """Runs one SD command at a time so the UI never blocks on the radio.

    Rename can take seconds (the firmware copies the file, because the SD
    library has no rename), and a listing is a multi-line exchange, so neither
    belongs on the GUI thread.
    """

    listing = QtCore.Signal(str, list)      # path, [(kind, name, size)]
    result = QtCore.Signal(str, bool, str)  # command, ok, message
    status = QtCore.Signal(str)
    progress = QtCore.Signal(int, int, float)   # done, total, bytes/s
    # A ("CALL", kind, fn) job: fn(ser) ran on this thread; result or exception.
    # How the Radios panel (radio_panel.py) borrows this connection.
    called = QtCore.Signal(str, object)

    def __init__(self, port, baud=115200, parent=None):
        super().__init__(parent)
        self._port, self._baud = port, baud
        self._queue = []
        self._lock = QtCore.QMutex()
        self._running = True
        self._cancel = False

    def cancel(self):
        """Stop the transfer in progress. Checked between blocks."""
        self._cancel = True

    def submit(self, command):
        with QtCore.QMutexLocker(self._lock):
            self._queue.append(command)

    def stop(self):
        self._running = False
        self.wait(3000)

    def run(self):
        try:
            # The block payloads are raw bytes with a CRC16 per block,
            # so this port must not touch them either.
            ser = serialport.open_port(self._port, self._baud,
                                       timeout=1.0)
        except serial.SerialException as exc:
            self.status.emit(f"Could not open {self._port}: {exc}")
            return
        self.status.emit(f"Connected to {self._port}")
        try:
            while self._running:
                with QtCore.QMutexLocker(self._lock):
                    cmd = self._queue.pop(0) if self._queue else None
                if isinstance(cmd, tuple) and cmd and cmd[0] == "CALL":
                    try:
                        out = cmd[2](ser)
                    except serial.SerialException:
                        raise
                    except Exception as exc:    # reported, not fatal
                        out = exc
                    self.called.emit(cmd[1], out)
                    continue
                if isinstance(cmd, tuple):
                    self._download(ser, *cmd)
                    continue
                if cmd is None:
                    ser.reset_input_buffer()
                    self.msleep(60)
                    continue
                self._run_one(ser, cmd)
        except serial.SerialException as exc:
            self.status.emit(f"Serial error: {exc}")
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self.status.emit("Disconnected")

    @staticmethod
    def _crc16(data):
        crc = 0xFFFF
        for b in data:
            crc ^= b << 8
            for _ in range(8):
                crc = (((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000
                       else (crc << 1) & 0xFFFF)
        return crc

    def _read_until(self, ser, pat, secs):
        buf = b""
        t0 = time.time()
        while time.time() - t0 < secs:
            chunk = ser.read(4096)
            if chunk:
                buf += chunk
                m = re.search(pat, buf)
                if m:
                    return buf, m
            else:
                time.sleep(0.005)
        return buf, None

    def _download(self, ser, name, dest):
        """GET/BLK a file off the card. Every block is CRC-checked.

        The car PAUSES TELEMETRY AND LOGGING for the duration - sdSendFile sets
        tlmPaused and clears sdReady - which is why this finishes with DONE
        rather than just closing: DONE calls sdEndTransfer() and the car is
        live again at once, where walking away leaves it muted for the 20 s
        idle timeout instead.

        Written to <dest>.part and renamed only on success, so a cancelled or
        failed transfer cannot leave a short file sitting there looking like a
        whole log.
        """
        self._cancel = False
        part = dest + ".part"
        try:
            ser.reset_input_buffer()
            ser.write(("GET %s\n" % name).encode())
            ser.flush()
            _buf, m = self._read_until(
                ser, rb"!BEGIN,([^,]+),(\d+),(\d+)\r?\n", 10.0)
            if not m:
                self.result.emit("GET " + name, False,
                                 "no reply to GET - is the file there?")
                return
            size, blk = int(m.group(2)), int(m.group(3))
            nblk = (size + blk - 1) // blk if size else 0

            out = bytearray()
            retries = 0
            t0 = time.time()
            self.progress.emit(0, size, 0.0)
            for i in range(nblk):
                if self._cancel or not self._running:
                    self.result.emit("GET " + name, False,
                                     "cancelled after %d of %d bytes"
                                     % (len(out), size))
                    return
                for _attempt in range(4):
                    ser.reset_input_buffer()
                    ser.write(("BLK %d\n" % i).encode())
                    ser.flush()
                    got, hm = self._read_until(
                        ser, rb"!BLK,(\d+),(\d+),(\d+)\r?\n", 6.0)
                    if not hm:
                        retries += 1
                        continue
                    want_len, want_crc = int(hm.group(2)), int(hm.group(3))
                    payload = got[hm.end():]
                    t1 = time.time()
                    while len(payload) < want_len and time.time() - t1 < 6.0:
                        chunk = ser.read(want_len - len(payload))
                        if chunk:
                            payload += chunk
                        else:
                            time.sleep(0.005)
                    payload = payload[:want_len]
                    if (len(payload) == want_len
                            and self._crc16(payload) == want_crc):
                        out += payload
                        break
                    retries += 1
                else:
                    self.result.emit(
                        "GET " + name, False,
                        "block %d of %d failed four times - stopped after "
                        "%d bytes" % (i + 1, nblk, len(out)))
                    return
                el = time.time() - t0
                self.progress.emit(len(out), size,
                                   len(out) / el if el > 0 else 0.0)

            with open(part, "wb") as fh:
                fh.write(out)
            if os.path.exists(dest):
                os.remove(dest)
            os.rename(part, dest)
            el = max(time.time() - t0, 1e-6)
            self.result.emit(
                "GET " + name, True,
                "%s: %s bytes in %s at %.1f kB/s (%d block retries)"
                % (os.path.basename(dest), format(len(out), ","),
                   _duration(el), len(out) / el / 1000.0, retries))
        except (serial.SerialException, OSError) as exc:
            self.result.emit("GET " + name, False, str(exc))
        finally:
            try:
                if os.path.exists(part):
                    os.remove(part)
            except OSError:
                pass
            # Give the car its telemetry and its logging back immediately.
            try:
                ser.write(b"DONE\n")
                ser.flush()
                self._read_until(ser, rb"!DONE", 3.0)
            except serial.SerialException:
                pass

    def _run_one(self, ser, cmd, timeout=40.0):
        """Send one command and pick its reply out of a shared wire.

        NOT with readline(). Binary telemetry frames share this port and a
        frame payload can contain 0x0A, so readline() returns a reply chopped
        in half with binary spliced into it - or a reply glued to the tail of
        a frame, which no startswith() test will ever match. Measured on this
        link: 90 of 1197 frames carried a 0x0A, so a listing came back a row
        short roughly 7% of the time, silently. The same misreading reported
        seventeen successful card moves as failures.

        Replies are matched anywhere in the accumulated buffer instead, which
        is what _read_until() below already does for the download path. A
        binary frame can hold bytes that look like the start of a reply; such
        a false match is harmless because it fails the field parse, whereas
        readline() would have destroyed the real reply.
        """
        ser.reset_input_buffer()
        ser.write((cmd + "\n").encode())
        ser.flush()
        entries, path, t0 = [], "/", time.time()
        listing_mode = cmd.upper().startswith("LIST")
        buf, at = b"", 0
        while time.time() - t0 < timeout:
            chunk = ser.read(4096)
            if not chunk:
                continue
            buf += chunk
            for m in RE_REPLY.finditer(buf, at):
                raw = m.group(0).decode("ascii", "replace").strip()
                at = m.end()
                if raw.startswith("!FILES"):
                    parts = raw.split(",", 1)
                    path = parts[1] if len(parts) > 1 else "/"
                elif raw.startswith("!DIR,"):
                    entries.append(("dir", raw.split(",", 1)[1], 0))
                elif raw.startswith("!FILE,"):
                    p = raw.split(",")
                    try:
                        entries.append(
                            ("file", p[1], int(p[2]) if len(p) > 2 else 0))
                    except (IndexError, ValueError):
                        pass        # a false match inside a binary frame
                elif raw.startswith("!ENDFILES"):
                    self.listing.emit(path, entries)
                    return
                elif raw.startswith("!OK"):
                    self.result.emit(cmd, True, raw)
                    return
                elif raw.startswith("!ERR"):
                    self.result.emit(cmd, False, raw.split(",", 1)[-1])
                    return
            # Keep the buffer bounded: a long listing runs for seconds with
            # telemetry streaming underneath it.
            if at > 65536:
                buf, at = buf[at:], 0
        if listing_mode:
            self.listing.emit(path, entries)
        else:
            self.result.emit(cmd, False, "timed out - no reply from the car")


# --------------------------------------------------------------- SD browser ---
class SdBrowser(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.worker = None
        self.path = "/"
        v = QtWidgets.QVBoxLayout(self)

        # This tab connects for FILE ACCESS. Live telemetry has its own
        # connection on the Live Telemetry tab.
        #
        # The two are MUTUALLY EXCLUSIVE because only one process can hold a
        # serial port: telemetry streams continuously through SerialReader,
        # while file access is request/response through SdWorker with its own
        # blocking reads. Each side refuses with a reason rather than letting
        # the second open fail with a bare "access denied".
        self.live = None            # set by AnalysisWindow.
        top = QtWidgets.QHBoxLayout()
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(240)
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.baud_combo.setCurrentText("115200")
        rescan = QtWidgets.QPushButton("Rescan")
        rescan.clicked.connect(self._scan_ports)
        self.connect_btn = QtWidgets.QPushButton(CONNECT_LABEL)
        self.connect_btn.setToolTip(
            "Browse and manage the SD card, and read, configure and scan the "
            "car and pit radios (the Radios panel). Pauses nothing on the "
            "car, but needs the port to itself, so live telemetry must be "
            "disconnected.")
        self.connect_btn.clicked.connect(self._toggle)
        top.addWidget(QtWidgets.QLabel("Port"))
        top.addWidget(self.port_combo)
        top.addWidget(QtWidgets.QLabel("Baud"))
        top.addWidget(self.baud_combo)
        top.addWidget(rescan)
        top.addWidget(self.connect_btn)
        top.addStretch(1)
        v.addLayout(top)

        self.conn_label = QtWidgets.QLabel("not connected")
        self.conn_label.setStyleSheet("color:#909090;")
        v.addWidget(self.conn_label)

        nav = QtWidgets.QHBoxLayout()
        self.up_btn = QtWidgets.QPushButton("Up")
        self.up_btn.clicked.connect(self._go_up)
        self.path_label = QtWidgets.QLabel("/")
        self.path_label.setStyleSheet("font-weight:bold;")
        refresh = QtWidgets.QPushButton("Refresh")
        refresh.clicked.connect(self.refresh)
        nav.addWidget(self.up_btn)
        nav.addWidget(self.path_label, 1)
        nav.addWidget(refresh)
        v.addLayout(nav)

        self.table = QtWidgets.QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["", "Name", "Size"])
        self.table.horizontalHeader().setStretchLastSection(False)
        self.table.horizontalHeader().setSectionResizeMode(
            1, QtWidgets.QHeaderView.Stretch)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.cellDoubleClicked.connect(self._double_click)
        v.addWidget(self.table, 1)

        ops = QtWidgets.QHBoxLayout()
        self.get_btn = QtWidgets.QPushButton("Download")
        self.get_btn.setToolTip(
            "Copy the selected file off the card over the radio.\n"
            "About %.1f kB/s, so the time is worth checking first - the "
            "button says how long before it starts." % (XFER_RATE_BPS / 1000.0))
        self.get_btn.clicked.connect(self._download)
        ops.addWidget(self.get_btn)
        for label, slot in (("New Folder", self._mkdir),
                            ("Rename", self._rename),
                            ("Move", self._move),
                            ("Delete", self._delete)):
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(slot)
            ops.addWidget(b)
        ops.addStretch(1)
        v.addLayout(ops)

        self.info = QtWidgets.QLabel(
            "Download copies a file off the card over the radio at about "
            "%.1f kB/s - fine for a short log or a .TRK, hours for a full "
            "session. The estimate is shown before it starts, and a card "
            "reader is still the quick way for a big one. Telemetry and "
            "on-car logging pause while a transfer runs."
            % (XFER_RATE_BPS / 1000.0))
        self.info.setWordWrap(True)
        self.info.setStyleSheet("color:#909090;")
        v.addWidget(self.info)

        self._scan_ports()

    # ---- connection
    def _scan_ports(self):
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem(f"{p.device}  ({p.description})", p.device)

    def _port(self):
        data = self.port_combo.currentData()
        if data:
            return data
        txt = self.port_combo.currentText()
        return txt.split()[0] if txt else ""

    def live_guard(self):
        """Veto reason for the live tab, or None. Installed as its port_guard."""
        if self.worker and self.worker.isRunning():
            return ("the Device tab (SD card + radios) is using the port - "
                    "disconnect it there")
        return None

    def _sync_conn(self):
        """Reflect what is connected here, and stay out of the live tab's way."""
        live_on = bool(self.live is not None and self.live.is_connected())
        file_on = bool(self.worker and self.worker.isRunning())
        self.connect_btn.setText(DISCONNECT_LABEL if file_on
                                 else CONNECT_LABEL)
        self.connect_btn.setEnabled(not live_on)
        if live_on:
            self.conn_label.setText(
                "live telemetry is using the port - disconnect it on the "
                "Live Telemetry tab")
        elif file_on:
            self.conn_label.setText("SD card + radios on %s" % self._port())
        else:
            self.conn_label.setText("not connected")

    def _toggle(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop()
            self.worker = None
            self._set_status("Disconnected")
            self._sync_conn()
            return
        if self.live is not None and self.live.is_connected():
            self.conn_label.setText(
                "telemetry is using the port - disconnect it first")
            return
        port = self._port()
        if not port:
            self.conn_label.setText("no serial port selected")
            return
        self.worker = SdWorker(port)
        self.worker.listing.connect(self._on_listing)
        self.worker.progress.connect(self._on_progress)
        self.worker.result.connect(self._on_result)
        self.worker.status.connect(self._set_status)
        self.worker.start()
        self._sync_conn()
        QtCore.QTimer.singleShot(400, self.refresh)

    def _set_status(self, text):
        w = self.window()
        if hasattr(w, "statusBar"):
            w.statusBar().showMessage(text, 6000)

    def _send(self, cmd):
        if not (self.worker and self.worker.isRunning()):
            QtWidgets.QMessageBox.information(self, "Not connected",
                                              "Connect to the car first.")
            return False
        self.worker.submit(cmd)
        return True

    # ---- navigation
    def refresh(self):
        self._send(f"LIST {self.path}")

    def _go_up(self):
        if self.path == "/":
            return
        self.path = "/" + "/".join(self.path.strip("/").split("/")[:-1])
        self.path = self.path if self.path.strip("/") else "/"
        self.refresh()

    def _double_click(self, row, _col):
        kind = self.table.item(row, 0).text()
        name = self.table.item(row, 1).text()
        if kind == "DIR":
            base = "" if self.path == "/" else self.path.rstrip("/")
            self.path = f"{base}/{name}"
            self.refresh()

    def _on_listing(self, path, entries):
        self.path_label.setText(path)
        self.table.setRowCount(len(entries))
        for r, (kind, name, size) in enumerate(entries):
            self.table.setItem(r, 0, QtWidgets.QTableWidgetItem(
                "DIR" if kind == "dir" else ""))
            self.table.setItem(r, 1, QtWidgets.QTableWidgetItem(name))
            txt = "" if kind == "dir" else f"{size:,}"
            item = QtWidgets.QTableWidgetItem(txt)
            item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            self.table.setItem(r, 2, item)
        self.table.resizeColumnToContents(0)
        self.table.resizeColumnToContents(2)
        total = sum(e[2] for e in entries)
        self._set_status(f"{len(entries)} entries, {total:,} bytes")

    def _on_result(self, cmd, ok, message):
        if getattr(self, "_progress", None):
            self._progress.close()
            self._progress = None
        if ok:
            self._set_status(message)
            self.refresh()
        else:
            QtWidgets.QMessageBox.warning(self, "Card operation failed", message)

    # ---- operations
    def _selected(self):
        rows = {i.row() for i in self.table.selectedIndexes()}
        if not rows:
            return None, None
        r = sorted(rows)[0]
        return self.table.item(r, 0).text(), self.table.item(r, 1).text()

    def _full(self, name):
        base = "" if self.path == "/" else self.path.rstrip("/")
        return f"{base}/{name}"

    def _mkdir(self):
        name, ok = QtWidgets.QInputDialog.getText(
            self, "New folder", "Name (8.3 format, e.g. SESSION1):")
        if ok and name.strip():
            self._send(f"MKDIR {self._full(name.strip())}")

    def _rename(self):
        kind, name = self._selected()
        if not name:
            return
        new, ok = QtWidgets.QInputDialog.getText(
            self, "Rename", "New name (8.3 format):", text=name)
        if ok and new.strip() and new.strip() != name:
            self._send(f"REN {self._full(name)} {self._full(new.strip())}")

    def _move(self):
        kind, name = self._selected()
        if not name:
            return
        dest, ok = QtWidgets.QInputDialog.getText(
            self, "Move", "Destination path (e.g. /SESSION1/TLM001.CSV):",
            text=self._full(name))
        if ok and dest.strip():
            self._send(f"MV {self._full(name)} {dest.strip()}")

    def _selected_size(self):
        rows = {i.row() for i in self.table.selectedIndexes()}
        if not rows:
            return 0
        txt = self.table.item(sorted(rows)[0], 2).text().replace(",", "")
        return int(txt) if txt.isdigit() else 0

    def _download(self):
        """Copy the selected file off the card, after saying what it costs.

        The estimate is the whole point of the dialog: this feature was taken
        out once because a session log takes hours over the radio, and the fix
        is to say so per file rather than to refuse every file. A short one is
        a couple of seconds and should feel like it, so the dialog defaults to
        OK while it is quick and to Cancel once it is not.
        """
        if not (self.worker and self.worker.isRunning()):
            QtWidgets.QMessageBox.information(self, "Not connected",
                                              "Connect to the car first.")
            return
        kind, name = self._selected()
        if not name:
            QtWidgets.QMessageBox.information(
                self, "Download", "Select a file on the card first.")
            return
        if kind == "DIR":
            QtWidgets.QMessageBox.information(
                self, "Download", "That is a folder. Open it and pick a file.")
            return
        size = self._selected_size()
        secs = size / float(XFER_RATE_BPS) if size else 0.0
        slow = secs > 120.0

        msg = ("%s is %s bytes.\n\nOver the radio at about %.1f kB/s that is "
               "%s." % (name, format(size, ","), XFER_RATE_BPS / 1000.0,
                        _duration(secs)))
        if slow:
            msg += ("\n\nThat is a long time to hold the link. A card reader "
                    "copies it in seconds.")
        msg += ("\n\nThe car stops sending telemetry and stops logging to the "
                "card until the transfer finishes.")
        if QtWidgets.QMessageBox.question(
                self, "Download " + name, msg,
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel if slow
                else QtWidgets.QMessageBox.Ok) != QtWidgets.QMessageBox.Ok:
            return

        # Beside the logs the Analysis tab already opens, so a log pulled off
        # the card is where that file dialog starts looking.
        start = os.path.join(paths.bundle_dir(), "sample_logs")
        try:
            os.makedirs(start, exist_ok=True)
        except OSError:
            start = paths.bundle_dir()
        dest, _f = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save " + name, os.path.join(start, name))
        if not dest:
            return

        self._progress = QtWidgets.QProgressDialog(
            "Downloading %s..." % name, "Cancel", 0, max(size, 1), self)
        self._progress.setWindowTitle("Download")
        self._progress.setWindowModality(QtCore.Qt.WindowModal)
        self._progress.setMinimumDuration(0)
        self._progress.canceled.connect(self.worker.cancel)
        self._progress.setValue(0)
        self._send((self._full(name), dest))

    def _on_progress(self, done, total, rate):
        if not getattr(self, "_progress", None):
            return
        self._progress.setValue(done)
        left = (total - done) / rate if rate > 0 else 0.0
        self._progress.setLabelText(
            "%s of %s bytes   %.1f kB/s   %s left"
            % (format(done, ","), format(total, ","), rate / 1000.0,
               _duration(left)))

    def _delete(self):
        kind, name = self._selected()
        if not name:
            return
        what = "folder" if kind == "DIR" else "file"
        if QtWidgets.QMessageBox.question(
                self, "Delete",
                f"Permanently delete the {what} '{name}' from the card?\n\n"
                "This cannot be undone.",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No) != QtWidgets.QMessageBox.Yes:
            return
        cmd = "RMDIR" if kind == "DIR" else "DEL"
        self._send(f"{cmd} {self._full(name)}")

    def closeEvent(self, event):
        if self.worker:
            self.worker.stop()
        super().closeEvent(event)


# ------------------------------------------------------------ filter settings ---
class FilterDialog(QtWidgets.QDialog):
    """Parameterised outlier filters.

    The defaults come from measuring a real session: its bad samples were a
    no-fix sentinel position (5.6% of the log), spliced NMEA sentences giving
    values like 3.4e6 knots, and a few incomplete fixes - not Gaussian noise.
    Hence plausibility and jump tests on by default, and the statistical spike
    filter off, since it can eat real transients.
    """

    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Filter settings")
        self.s = settings
        form = QtWidgets.QFormLayout(self)

        self.cb_range = QtWidgets.QCheckBox("Reject values outside physical limits")
        self.cb_range.setChecked(settings.range_limits)
        form.addRow(self.cb_range)

        self.cb_gps = QtWidgets.QCheckBox("Reject GPS far from the session")
        self.cb_gps.setChecked(settings.gps_plausibility)
        self.sp_radius = QtWidgets.QDoubleSpinBox()
        self.sp_radius.setRange(0.1, 500.0)
        self.sp_radius.setSuffix(" km")
        self.sp_radius.setValue(settings.gps_radius_km)
        form.addRow(self.cb_gps)
        form.addRow("    radius from median", self.sp_radius)

        self.cb_tele = QtWidgets.QCheckBox("Reject GPS teleports")
        self.cb_tele.setChecked(settings.gps_teleport)
        self.sp_speed = QtWidgets.QDoubleSpinBox()
        self.sp_speed.setRange(10.0, 1000.0)
        self.sp_speed.setSuffix(" kn")
        self.sp_speed.setValue(settings.max_speed_kn)
        form.addRow(self.cb_tele)
        form.addRow("    implied speed over", self.sp_speed)

        self.cb_hampel = QtWidgets.QCheckBox(
            "Spike filter (Hampel, median/MAD) - may remove real transients")
        self.cb_hampel.setChecked(settings.hampel)
        self.sp_win = QtWidgets.QSpinBox()
        self.sp_win.setRange(3, 101)
        self.sp_win.setSingleStep(2)
        self.sp_win.setSuffix(" samples")
        self.sp_win.setValue(settings.hampel_window)
        self.sp_sig = QtWidgets.QDoubleSpinBox()
        self.sp_sig.setRange(1.0, 20.0)
        self.sp_sig.setSuffix(" MADs")
        self.sp_sig.setValue(settings.hampel_sigmas)
        form.addRow(self.cb_hampel)
        form.addRow("    window", self.sp_win)
        form.addRow("    threshold", self.sp_sig)

        self.cb_lp = QtWidgets.QCheckBox(
            "Low-pass smoothing (zero phase lag, forward+backward)")
        self.cb_lp.setChecked(settings.lowpass)
        self.sp_hz = QtWidgets.QDoubleSpinBox()
        self.sp_hz.setRange(0.1, 20.0)
        self.sp_hz.setSingleStep(0.5)
        self.sp_hz.setSuffix(" Hz")
        self.sp_hz.setValue(settings.lowpass_hz)
        self.sp_pass = QtWidgets.QSpinBox()
        self.sp_pass.setRange(1, 4)
        self.sp_pass.setSuffix(" x fwd+back")
        self.sp_pass.setValue(settings.lowpass_passes)
        self.cb_lpgps = QtWidgets.QCheckBox(
            "    also smooth lat/lon (changes lap times)")
        self.cb_lpgps.setChecked(settings.lowpass_gps)
        form.addRow(self.cb_lp)
        form.addRow("    cutoff", self.sp_hz)
        form.addRow("    passes", self.sp_pass)
        form.addRow(self.cb_lpgps)

        box = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        box.accepted.connect(self.accept)
        box.rejected.connect(self.reject)
        form.addRow(box)

    def result_settings(self):
        self.s.update(
            range_limits=self.cb_range.isChecked(),
            gps_plausibility=self.cb_gps.isChecked(),
            gps_radius_km=self.sp_radius.value(),
            gps_teleport=self.cb_tele.isChecked(),
            max_speed_kn=self.sp_speed.value(),
            hampel=self.cb_hampel.isChecked(),
            hampel_window=self.sp_win.value(),
            hampel_sigmas=self.sp_sig.value(),
            lowpass=self.cb_lp.isChecked(),
            lowpass_hz=self.sp_hz.value(),
            lowpass_passes=self.sp_pass.value(),
            lowpass_gps=self.cb_lpgps.isChecked())
        return self.s


# -------------------------------------------------------------- lap analysis ---
class LapAnalysis(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.rows = None
        self.log_path = ""      # the open log, recorded in a saved reference
        self.track = None
        self.laps = []
        self.curves = {}
        self.raw = {}                       # unfiltered channels, as loaded
        self.generic = set()                # channels from the log's own
                                            # header that FIELDS does not
                                            # know: plotted, never processed
        self.data = {}
        self.t = None
        self.s = None                       # distance into lap, once projected
        self.lateral = None
        self.settings = flt.FilterSettings()
        # Estimator output, kept separate from `raw` so a change of filter
        # settings does not discard it and so it is never filtered twice.
        self.fused = {}
        # The loaded reference lap, and every one found on disk. `ref` is the
        # dict straight out of the file - the same shape save_reference_lap
        # writes, so the two cannot drift apart. `_extra_refs` holds ones
        # loaded from outside the directory, which a rescan must not drop.
        self.ref = None
        self.references = {}
        self._extra_refs = {}
        self._ref_cache = {}                # path -> (mtime, size, ref)
        self.ref_curve = None               # the reference's line on the map
        self.map_curves = []                # per-lap traces drawn on the map
        self.map_fused_curves = []          # the same laps, fused position
        self.map_marks = []                 # cursor positions drawn on the map
        self._map_laps = []                 # (lap index, colour) in palette order
        self._map_framed = False
        self.log_curves = []                # the whole log's path and its ends

        v = QtWidgets.QVBoxLayout(self)
        bar = QtWidgets.QHBoxLayout()
        open_btn = QtWidgets.QPushButton("Open log...")
        open_btn.clicked.connect(self.open_log)
        self.track_combo = QtWidgets.QComboBox()
        self.track_combo.addItems(lt.Track.available() or ["(no tracks)"])
        self.s1 = QtWidgets.QDoubleSpinBox()
        self.s2 = QtWidgets.QDoubleSpinBox()
        for sb, default in ((self.s1, 33.0), (self.s2, 66.0)):
            sb.setRange(0.0, 100.0)
            sb.setSuffix(" %")
            sb.setValue(default)
            sb.setToolTip(
                "Sector boundary as a percentage of lap length.\n\n"
                "Loaded from the track's own file when it has sectors saved - "
                "set them on the Track Editor tab and they appear here. "
                "Changing them here affects this analysis only; the Track "
                "Editor is what writes them back to the file.")
        # Boundaries saved with the track are the ones to use. Without this the
        # boxes sat at 33/66 whatever the venue, and a sector layout chosen in
        # the Track Editor was invisible on the tab that reports sector times.
        self.track_combo.currentIndexChanged.connect(self._load_track_sectors)
        analyse = QtWidgets.QPushButton("Analyse")
        analyse.clicked.connect(self.analyse)
        filt_btn = QtWidgets.QPushButton("Filters...")
        filt_btn.clicked.connect(self.edit_filters)
        save_btn = QtWidgets.QPushButton("Save lap as reference")
        save_btn.clicked.connect(self.save_reference_lap)
        bar.addWidget(open_btn)
        bar.addWidget(QtWidgets.QLabel("Track"))
        bar.addWidget(self.track_combo)
        bar.addWidget(QtWidgets.QLabel("Sector 1 at"))
        bar.addWidget(self.s1)
        bar.addWidget(QtWidgets.QLabel("Sector 2 at"))
        bar.addWidget(self.s2)
        bar.addWidget(analyse)
        bar.addWidget(filt_btn)
        bar.addWidget(save_btn)

        # Loading one back in. Separate from "Upload lap as car reference" on
        # purpose: that SENDS a lap to the car, this READS one for comparison
        # here, and the two were easy to confuse when only the first existed.
        self.ref_combo = _RefCombo(self._scan_references)
        self.ref_combo.setMinimumWidth(240)
        self.ref_combo.setToolTip(
            "Overlay a lap saved earlier with \"Save lap as reference\", so "
            "this log can be measured against it.\n\n"
            "Drawn as a pale dashed ghost on every channel row, and available "
            "to the delta row as the thing to measure against. Shown on the "
            "LAP DISTANCE axis only: two laps line up by distance into the "
            "lap and by nothing else.\n\n"
            "The list is re-read from gui/reference_laps each time it is "
            "opened, so a lap just saved is already in it.")
        self.ref_combo.currentIndexChanged.connect(self._ref_changed)
        ref_browse = QtWidgets.QPushButton("...")
        ref_browse.setFixedWidth(28)
        ref_browse.setToolTip("Load a reference lap from elsewhere on disk.")
        ref_browse.clicked.connect(self.browse_reference)
        bar.addWidget(QtWidgets.QLabel("Compare to"))
        bar.addWidget(self.ref_combo)
        bar.addWidget(ref_browse)
        bar.addStretch(1)
        v.addLayout(bar)

        self.file_label = QtWidgets.QLabel("no log loaded")
        self.file_label.setStyleSheet("color:#909090;")
        v.addWidget(self.file_label)
        self.fuse_btn = QtWidgets.QPushButton("Compute fused channels")
        self.fuse_btn.setToolTip(
            "Run the IMU/GPS estimator over this log and add the fused_* "
            "channels (car-frame accelerations, body rates, attitude).\n"
            "Takes a few seconds - see estimator.md for the conventions.")
        self.fuse_btn.clicked.connect(self._derive_fused)
        v.addWidget(self.fuse_btn)

        self.fuse_label = QtWidgets.QLabel("")
        self.fuse_label.setWordWrap(True)
        self.fuse_label.setStyleSheet("color:#80a0c0;")
        v.addWidget(self.fuse_label)

        self.ref_label = QtWidgets.QLabel("")
        self.ref_label.setWordWrap(True)
        v.addWidget(self.ref_label)

        self.filter_label = QtWidgets.QLabel("")
        self.filter_label.setWordWrap(True)
        self.filter_label.setStyleSheet("color:#c08040;")
        v.addWidget(self.filter_label)

        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        left = QtWidgets.QWidget()
        left_v = QtWidgets.QVBoxLayout(left)
        left_v.setContentsMargins(0, 0, 0, 0)

        # X axis: a log with no laps - or no GPS at all - must still be fully
        # viewable, so plotting against session time never depends on the track
        # or on lap detection succeeding.
        xrow = QtWidgets.QHBoxLayout()
        self.x_combo = QtWidgets.QComboBox()
        self.x_combo.addItems(["Session time (s)", "Lap distance (m)"])
        self.x_combo.setCurrentIndex(1)      # distance once laps are found
        self.x_combo.currentIndexChanged.connect(self._replot)
        xrow.addWidget(QtWidgets.QLabel("X axis"))
        xrow.addWidget(self.x_combo, 1)
        left_v.addLayout(xrow)

        # What the delta row measures against. Explicit rather than inferred
        # from whether a reference happens to be loaded: "delta" with no stated
        # baseline is the kind of number that gets quoted at a driver and then
        # turns out to have meant something else.
        drow_sel = QtWidgets.QHBoxLayout()
        self.delta_combo = QtWidgets.QComboBox()
        self.delta_combo.addItem("fastest lap in this log", "best")
        self.delta_combo.addItem("the loaded reference lap", "ref")
        self.delta_combo.setToolTip(
            "The baseline for the bottom row.\n\n"
            "Fastest lap in this log answers \"which of today\'s laps was "
            "best, and where\". The reference lap answers \"am I quicker "
            "than the day I was quick\" - and it is the only one of the two "
            "that can say the whole session was off the pace.\n\n"
            "Positive is slower than the baseline, on both.")
        self.delta_combo.currentIndexChanged.connect(self._replot)
        drow_sel.addWidget(QtWidgets.QLabel("Delta vs"))
        drow_sel.addWidget(self.delta_combo, 1)
        left_v.addLayout(drow_sel)

        self.table = QtWidgets.QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(
            ["Lap", "Time", "S1", "S2", "S3", "Delta"])
        self.table.setToolTip(
            "The last row is the OPTIMAL lap: each sector's fastest, summed. "
            "It is the lap already driven in pieces, so it is the honest "
            "target - and the gap to the best real lap is where the time is.")
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.itemSelectionChanged.connect(self._replot)
        left_v.addWidget(self.table, 1)

        # Push a chosen lap to the car as its predictive reference. The car
        # adopts a faster lap of its own immediately and overwrites this, which
        # is the right precedence: a lap the driver actually drove today beats
        # one picked off a laptop.
        refrow = QtWidgets.QHBoxLayout()
        self.ref_btn = QtWidgets.QPushButton("Upload reference to car...")
        self.ref_btn.setToolTip(
            "Send a lap to the car as the reference its live delta and "
            "predicted lap are measured against.\n\n"
            "You are asked which: the lap selected in the table, or the one "
            "loaded in \"Compare to\" - which may be from another session "
            "entirely.\n\n"
            "THE CAR KEEPS ONE REFERENCE, tagged with the venue it belongs "
            "to, and this replaces it. It is applied only where the tag "
            "matches, so the venue below matters: a lap tagged with the wrong "
            "track shows a confident delta against a lap nobody drove there.\n\n"
            "The car still adopts a faster lap of its own the moment it "
            "drives one, which is the right precedence.")
        self.ref_btn.clicked.connect(self.upload_reference)
        self.ref_track = QtWidgets.QComboBox()
        # Indices into the firmware's TRACKS[]. "leave as detected" sends 255,
        # which the car reads as "do not change the track" - and that is the
        # right default, because the car detects the DIRECTION of travel from
        # the first crossing and the GUI has no way to know it. Send the
        # "TRACKS" command to have the car list these back.
        self.ref_track.setToolTip(
            "Which venue the uploaded reference belongs to.\n\n"
            "Rebuilt from the car's own table as soon as the Estimator tab "
            "has read it. That table is the card's /TRACKS directory, so "
            "adding or removing a venue file renumbers the rest - which is "
            "why this list is read from the car rather than assumed.\n\n"
            "\"Leave as the car detected\" sends 255. Where the lap's own "
            "venue is known - it is, for a loaded reference, and for a log "
            "analysed against a track - that venue is used instead and the "
            "log says so. 255 really does mean ANY venue on the car, which is "
            "rarely what you want.")
        self.ref_track.addItem("leave as the car detected", 255)
        for i, name in enumerate(("testbed", "testbed_rev",
                                  "chuckwalla", "chuckwalla_rev")):
            self.ref_track.addItem(name, i)
        refrow.addWidget(self.ref_btn)
        refrow.addWidget(self.ref_track, 1)
        left_v.addLayout(refrow)

        # Channel picker: "show me everything in this file" is the common case
        # when a session is suspect, so any channel can be plotted, not just
        # speed.
        left_v.addWidget(QtWidgets.QLabel("Channels"))
        self.chan_list = QtWidgets.QListWidget()
        self.chan_list.setSelectionMode(
            QtWidgets.QAbstractItemView.ExtendedSelection)
        self.chan_list.itemSelectionChanged.connect(self._replot)
        left_v.addWidget(self.chan_list, 2)
        # No hard minimum: the splitter should be free to give this column's
        # width to the map or the plots. A minimum here meant dragging simply
        # stopped, with no way to reclaim the space.
        left.setMinimumWidth(120)
        split.addWidget(left)

        # Same offline satellite map as the live tab, showing the selected laps
        # in the same colours as the traces, so a feature in a channel can be
        # located on the track.
        self.map = MapView()
        map_box = QtWidgets.QWidget()
        map_v = QtWidgets.QVBoxLayout(map_box)
        map_v.setContentsMargins(0, 0, 0, 0)
        map_row = QtWidgets.QHBoxLayout()
        self.map_raw_cb = QtWidgets.QCheckBox("Raw GPS (solid)")
        self.map_raw_cb.setChecked(True)
        self.map_raw_cb.setToolTip("Each lap's GPS path, in the lap's colour.")
        self.map_fused_cb = QtWidgets.QCheckBox("Fused (dotted)")
        self.map_fused_cb.setToolTip(
            "The car's own GPS + IMU position (fusedLat / fusedLon) as logged,\n"
            "or the phone's (phoneLat / phoneLon) in a phone log,\n"
            "in the lap's colour. Cursor markers stay on the raw GPS path.")
        for _cb in (self.map_raw_cb, self.map_fused_cb):
            _cb.toggled.connect(self._map_paths_changed)
            map_row.addWidget(_cb)
        self.map_log_cb = QtWidgets.QCheckBox("Whole log")
        self.map_log_cb.setChecked(True)
        self.map_log_cb.setToolTip(
            "Everywhere this log went, laps or not: green dot at the first "
            "fix, red square at the last.\n"
            "The line breaks where there was no GPS fix.")
        self.map_log_cb.toggled.connect(self._map_paths_changed)
        map_row.addWidget(self.map_log_cb)
        map_row.addStretch(1)
        map_v.addLayout(map_row)
        map_v.addWidget(self.map, 1)
        split.addWidget(map_box)

        # Stacked rows: one plot per channel plus a delta row pinned last,
        # each with its own value box on the right. A grid (rather than a
        # GraphicsLayout) is what lets a Qt list widget sit exactly alongside
        # each plot row.
        self.plot_rows = []
        self.cursor_x = None
        self._value_split = [760, 200]      # remembered across rebuilds
        self._syncing = False
        self.plot_area = QtWidgets.QScrollArea()
        self.plot_area.setWidgetResizable(True)
        self.plot_host = QtWidgets.QWidget()
        self.plot_grid = QtWidgets.QGridLayout(self.plot_host)
        self.plot_grid.setContentsMargins(0, 0, 0, 0)
        self.plot_grid.setSpacing(2)
        self.plot_grid.setColumnStretch(0, 1)
        self.plot_area.setWidget(self.plot_host)
        split.addWidget(self.plot_area)
        split.setSizes([360, 380, 820])
        v.addWidget(split, 1)

        # Last, not with the toolbar: filling the picker can adopt a reference
        # and the handler touches the table and the delta picker, which do not
        # exist until here.
        self._scan_references()

    # ---- data
    def open_log(self):
        start = os.path.join(paths.bundle_dir(), "sample_logs")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open telemetry log", start if os.path.isdir(start) else "",
            "Telemetry CSV (*.csv *.CSV);;All files (*)")
        if not path:
            return
        if phone_log.is_phone_log(path):
            self._open_phone_log(path)
            return
        # The log's own column header, when it has one. A device that writes
        # this format and has channels the car does not - the model rocket's
        # rssi/snr/hdop/vbat/mode - names them there, and without this they are
        # parsed by nobody. No header means the car's positional FIELDS.
        columns = log_columns(path)
        rows = load_log(self, path, columns=columns)
        if rows is None:
            self._say("cancelled - %s not loaded" % os.path.basename(path))
            return
        if not rows:
            QtWidgets.QMessageBox.warning(
                self, "Nothing to read",
                "No valid '$' telemetry records in that file.")
            return
        self.rows = rows
        # Pull every numeric channel into arrays now. The log is viewable from
        # this point on, with no track selected and before any lap detection -
        # if a session is suspect, "is there anything in this file at all?" is
        # the first question, and it must not depend on laps being found.
        self.t = np.array([r.get("uptime", np.nan) for r in rows], float)
        self.raw = {}
        self.generic = set()
        for name, kind in columns:
            if kind == "text" or name is None:
                continue
            col = np.array([r.get(name, np.nan) for r in rows], float)
            if np.isfinite(col).any():
                self.raw[name] = col
                if kind == GENERIC:
                    self.generic.add(name)
        self._log_opened(path, ("speedMph", "accelX"))

    def _open_phone_log(self, path):
        """The phone app's own log: its readings, filtered like any other's."""
        log = load_log(self, path, reader=phone_log.read_phone_log)
        if log is None:
            self._say("cancelled - %s not loaded" % os.path.basename(path))
            return
        raw = log.channels()
        fused = log.filtered(raw["uptime"]) if "uptime" in raw else {}
        if len(raw) + len(fused) < 2:
            QtWidgets.QMessageBox.warning(
                self, "Nothing to read",
                "This phone log has no sensor or GPS readings in it.")
            return
        self.t = raw["uptime"]
        self.rows = range(len(self.t))      # only ever counted
        self.raw = raw
        self.generic = {k for k in phone_log.UNFILTERED if k in raw}
        self._log_opened(
            path, ("phoneSpeed", "phoneAccLat") if fused
            else ("speedMph", "phoneAccelX"),
            "phone log, %d of %d GPS fixes usable, %s"
            % (log.used, log.fixes, "laps by the phone's filter" if fused
               else "no filter in it: path between them filled in"), fused)

    def _log_opened(self, path, defaults, phone=None, fused=None):
        """Show what open_log has put in self.t, self.raw and self.generic."""
        self.log_path = path
        self.fused = fused or {}        # a phone log brings its own
        # The estimator is built on the car's IMU and its mounting.
        self.fuse_btn.setEnabled(phone is None)
        self.fuse_label.setText("" if phone is None
                                else "not available for a phone log")
        self._apply_filters()
        self.s = None
        self._map_framed = False
        # The path of the log just opened, before any lap detection: "where
        # was this?" is how you tell one TLMnnn.CSV from another.
        self._draw_log_path(frame=True)
        self.laps = []
        self.table.setRowCount(0)

        # Built through _refresh_channel_list rather than by hand, so a
        # generic channel carries the same unit label and UserRole name as
        # every other one - the list used to add bare text here, which meant
        # the two code paths disagreed about what an item's text was.
        self._refresh_channel_list()
        self.chan_list.blockSignals(True)
        # _refresh_channel_list carries the previous selection over, which is
        # what you want when stepping through a session's logs. The defaults
        # apply only when nothing carried over - otherwise opening a second
        # file would re-add speedMph to a deliberately narrowed selection.
        if not self.chan_list.selectedItems():
            for r in range(self.chan_list.count()):
                if self._chan_name(self.chan_list.item(r)) in defaults:
                    self.chan_list.item(r).setSelected(True)
        if not self.chan_list.selectedItems() and self.chan_list.count():
            self.chan_list.item(0).setSelected(True)
        self.chan_list.blockSignals(False)

        lat = self.data.get("latitude")
        fixes = int(np.sum(np.isfinite(lat) & (lat != 0))) if lat is not None else 0
        dur = self.t[-1] - self.t[0] if len(self.t) > 1 else 0.0
        self.file_label.setText(
            f"{os.path.basename(path)} - {len(self.rows):,} records, {dur:.1f} s, "
            f"{len(self.data)} channels, {fixes:,} with a GPS fix"
            + ("   (%s)" % phone if phone
               else f"   ({len(self.generic)} from the file's own header, "
               f"unprocessed)" if self.generic else "")
            + ("   (no GPS - lap timing unavailable, data still plotted)"
               if fixes < 10 else ""))
        self.x_combo.setCurrentIndex(0)      # nothing analysed yet; analyse()
                                             # switches to distance once laps
                                             # are found
        self._replot()

    def upload_reference(self):
        """Send a reference lap to the car: the selected lap, or the loaded one.

        The car keeps one reference PER VENUE (/TRACKS/<name>.REF) and an upload
        replaces only that venue's, so it must be tagged with the right one.
        Firmware before 2026-12-29 kept a single one, which this also works with.
        """
        est = getattr(self, "estimator", None)
        if est is None or not (est.worker and est.worker.isRunning()):
            QtWidgets.QMessageBox.information(
                self, "Not connected",
                "Connect to the car on the Estimator Setup tab first.\n\n"
                "That tab owns the serial link; opening a second one to the "
                "same radio would just fight with it.")
            return
        # The car's own venue table, if it has been read. Its slots are the
        # card's /TRACKS files in directory order, so adding or removing one
        # renumbers the rest; where the car has told us, it wins.
        self._sync_ref_track_combo(est)

        lap = self._selected_lap()
        source = self._choose_upload_source(lap)
        if source is None:
            return

        if source == "lap":
            built = self._profile_for_lap(lap)
            venue = self.track.name if self.track is not None else None
            label = "lap %d, %s" % (lap["number"],
                                    lt.format_time(lap["lap_time"]))
            lap_ms = int(round(lap["lap_time"] * 1000.0))
        else:
            built = self._profile_for_ref()
            venue = self.ref["track"]
            label = "reference %s, %s" % (self.ref["name"],
                                          lt.format_time(
                                              self.ref["lap_time_s"]))
            lap_ms = int(round(float(self.ref["lap_time_s"]) * 1000.0))
        if built is None:
            return
        prof, count, src = built

        tagged = self._resolve_venue(venue, est)
        if tagged is None:
            return
        track, venue_note = tagged

        lines = ["REF BEGIN %d %d %d" % (track, lap_ms, count)]
        # Twenty values a line keeps every line inside the car's 200-byte
        # command buffer with room for the checksum.
        for i in range(0, count, 20):
            chunk = prof[i:i + 20]
            lines.append("REF %d %s" % (i, " ".join(str(int(v)) for v in chunk)))
        lines.append("REF END")
        sec = self._sector_line(venue)
        if sec:
            lines.append(sec)
        # Same CRC16 the telemetry and CAL lines carry. A reference
        # corrupted in flight would show the driver a confident delta against
        # a lap that never existed, so the car refuses any line that fails it.
        from estimator_tab import crc16
        lines = [ln + "*%04X" % crc16(ln[4:].encode("ascii")) for ln in lines]
        # Read back what the car now holds for that venue, rather than assume it.
        # Older firmware ignores the number and reports its one reference.
        lines.append("BEST" if track == 255 else "BEST %d" % track)

        est.send_lines(lines, "%s, %d points from %s; %s"
                               % (label, count, src, venue_note))
        self._say("uploading %s as the car's reference (%d lines) - it "
                  "replaces the one the car held for that venue. Watch the "
                  "Estimator Setup log." % (label, len(lines)), 10000)

    def _selected_lap(self):
        """The one selected lap, or None.

        The optimal and reference rows are not selectable, so they cannot be
        picked up here - but this indexes self.laps[] directly, and a future
        extra row in the table should not be able to reach it either.
        """
        sel = [r for r in sorted({i.row() for i in
                                  self.table.selectedIndexes()})
               if r < len(self.laps)]
        return self.laps[sel[0]] if len(sel) == 1 else None

    def _choose_upload_source(self, lap):
        """"lap", "ref", or None if there is nothing to send or it was cancelled.

        Asked rather than inferred whenever both exist. They are genuinely
        different things - a lap from the log on screen, against a lap saved
        from some other session - and the car will keep only one of them.
        """
        if lap is None and not self.ref:
            QtWidgets.QMessageBox.information(
                self, "Nothing to upload",
                "Select one lap in the table, or load a saved lap with "
                "\"Compare to\", and it can be sent to the car as its "
                "reference.")
            return None
        if lap is None:
            return "ref"
        if not self.ref:
            return "lap" if self._confirm_incomplete(lap) else None

        box = QtWidgets.QMessageBox(self)
        box.setWindowTitle("Which lap?")
        box.setText("The car keeps ONE reference lap and this will replace it.")
        box.setInformativeText(
            "Selected lap %d from this log: %s\n"
            "Loaded reference %s (%s): %s\n\n"
            "Both are sent the same way - a time-versus-distance profile the "
            "car compares the current lap against."
            % (lap["number"], lt.format_time(lap["lap_time"]),
               self.ref["name"], self.ref["track"],
               lt.format_time(self.ref["lap_time_s"])))
        b_lap = box.addButton("Selected lap %d" % lap["number"],
                              QtWidgets.QMessageBox.AcceptRole)
        b_ref = box.addButton("Reference %s" % self.ref["name"],
                              QtWidgets.QMessageBox.AcceptRole)
        box.addButton(QtWidgets.QMessageBox.Cancel)
        box.setDefaultButton(b_lap)
        box.exec()
        if box.clickedButton() is b_lap:
            # Only now, with the lap actually chosen, is it worth warning
            # about: the user may have been about to pick the reference.
            return "lap" if self._confirm_incomplete(lap) else None
        if box.clickedButton() is b_ref:
            return "ref"
        return None

    def _confirm_incomplete(self, lap):
        """True unless the user backs out of sending an incomplete lap.

        An out-lap joined part way round reports 0 for the sectors it never
        crossed and its "time" is not a lap time - but uploading one
        deliberately is still a legitimate thing to want, so this asks rather
        than refuses.
        """
        if lap.get("complete") and lap.get("record", True):
            return True
        if lap.get("complete"):
            return QtWidgets.QMessageBox.question(
                self, "Slow at the line",
                "Lap %d started or ended below %.0f mph at the start/finish "
                "line, so its time may be a second or more out.\n\nUpload it "
                "anyway?" % (lap["number"], lt.RECORD_MPH)
                ) == QtWidgets.QMessageBox.Yes
        return QtWidgets.QMessageBox.question(
            self, "Incomplete lap",
            "Lap %d is marked incomplete - it did not cross every sector, so "
            "its time is not comparable.\n\nUpload it anyway?"
            % lap["number"]) == QtWidgets.QMessageBox.Yes

    def _profile_for_lap(self, lap):
        """(profile, count, axis description) for a lap out of this log."""
        # The distance axis MUST be the one the car uses. Since 2026-10-06 that
        # is centreline arc length wherever the venue is mapped, which is
        # exactly what `self.s` already holds - the same projection, run on the
        # PC. Where the car has no map it integrates ground speed instead, and
        # `integrated_distance` reproduces that.
        if self.s is not None and np.isfinite(self.s).any():
            dist = self.s
            src = "centreline arc length (what the car projects onto)"
        else:
            speed = self.raw.get("fusedSpeed")
            src = "integrated fusedSpeed - no track loaded"
            if speed is None or not np.isfinite(speed).any():
                speed = self.raw.get("speedMph")
                src = "integrated speedMph - no track, and no fused channels"
            if speed is None:
                QtWidgets.QMessageBox.warning(
                    self, "No distance axis",
                    "Load a track, or open a log with a speed channel.")
                return None
            dist = np.full(len(self.t), np.nan)
            m = lt.lap_slice(self.t, lap)
            dist[m] = lt.integrated_distance(self.t, speed, m)

        prof, count = lt.reference_profile(self.t, dist, lap)
        if prof is None:
            QtWidgets.QMessageBox.warning(
                self, "Could not build a profile",
                "That lap did not yield a usable time-versus-distance "
                "profile - too few samples, or never above the speed gate.")
            return None
        return prof, count, src

    def _profile_for_ref(self):
        """(profile, count, axis description) for the loaded reference lap.

        A saved reference has no raw samples - it was resampled onto a fixed
        distance grid on the way to the file - so the profile is interpolated
        off that curve. The grid came from the centreline projection, the same
        axis the car uses wherever the venue is mapped.
        """
        prof, count = lt.profile_from_curve(self.ref["distance_m"],
                                            self.ref["elapsed_s"])
        if prof is None:
            QtWidgets.QMessageBox.warning(
                self, "Could not build a profile",
                "%s does not hold a usable time-versus-distance curve."
                % self.ref["name"])
            return None
        step = (self.ref["distance_m"][1] - self.ref["distance_m"][0]
                if len(self.ref["distance_m"]) > 1 else 0.0)
        return (prof, count,
                "the saved curve (%d points at %.2f m, resampled to %.0f m)"
                % (len(self.ref["distance_m"]), step, lt.REF_STEP_M))

    def _sector_line(self, venue):
        """The SEC line to send with this reference, or "".

        The boundaries go in METRES. The spin boxes are a percentage of lap
        length, but the car knows its own lap length and a percentage would
        quietly mean something different if a centreline were ever re-fetched
        at a slightly different length. The car stores them in the file with
        the reference, so they belong to the track in the same way and survive
        a power cycle with it.

        They must belong to the venue being TAGGED, not to whatever track the
        tab happens to have analysed: sending the testbed's boundaries with a
        Chuckwalla reference would split every lap there in the wrong places.
        """
        if venue is None:
            return ""
        if self.track is not None and self.track.name == venue:
            L = self.track.length
            return "SEC %.1f %.1f" % (L * self.s1.value() / 100.0,
                                      L * self.s2.value() / 100.0)
        try:
            trk = lt.Track.load(venue)
        except Exception:
            return ""
        bounds = trk.sector_bounds()
        if len(bounds) < 2:
            self._say("%s has no saved sector boundaries, so the car keeps "
                      "the ones it has" % venue, 8000)
            return ""
        return "SEC %.1f %.1f" % (bounds[0], bounds[1])

    def reload_tracks(self):
        """Rebuild the venue list after the Track Editor changed it.

        Keeps the selection BY NAME, because the index moves when a venue
        earlier in the alphabet is deleted and the combo would then silently
        point at a different circuit.

        Returns the name it LOST, or None. A selection whose venue has gone
        falls back to the first entry, and the laps on screen stay exactly as
        they are - they were timed against a curve that was real at the time -
        but the combo is then naming a circuit that had nothing to do with
        them, so the caller gets told rather than left to notice.
        """
        was = self.track_combo.currentText()
        self.track_combo.blockSignals(True)
        self.track_combo.clear()
        self.track_combo.addItems(lt.Track.available() or ["(no tracks)"])
        i = self.track_combo.findText(was)
        self.track_combo.setCurrentIndex(max(0, i))
        self.track_combo.blockSignals(False)
        return None if (i >= 0 or was in ("", "(no tracks)")) else was

    def _sync_ref_track_combo(self, est):
        """Rebuild the venue picker from the car's own table, if it has one.

        The compiled list here is a guess about a car that can be re-ordered
        from its card. Where the car has told us what it holds, that is the
        authority - and getting the id right matters, because the car files the
        reference under that venue and uses it only there.
        """
        table = getattr(est, "car_tracks", None)
        if not table:
            return
        keep = self.ref_track.currentData()
        self.ref_track.blockSignals(True)
        self.ref_track.clear()
        self.ref_track.addItem("leave as the car detected", 255)
        for slot in sorted(table):
            self.ref_track.addItem("%s (slot %d)" % (table[slot], slot), slot)
        i = self.ref_track.findData(keep)
        self.ref_track.setCurrentIndex(max(0, i))
        self.ref_track.blockSignals(False)

    def _resolve_venue(self, venue, est):
        """(track id to send, note for the log), or None if the user cancelled.

        The car stores a reference for each venue and uses it only there. One
        tagged 255 is used wherever a venue has none of its own. So this is where a reference stops being "a lap" and
        becomes "the reference FOR Chuckwalla reverse".
        """
        table = getattr(est, "car_tracks", None) or {}
        slot = None
        for i, name in table.items():
            if venue and name.lower() == venue.lower():
                slot = i
                break
        if slot is None and venue:
            # Fall back to the local track list this combo was built from.
            i = self.ref_track.findText(venue, QtCore.Qt.MatchStartsWith)
            if i > 0 and isinstance(self.ref_track.itemData(i), int):
                slot = self.ref_track.itemData(i)

        chosen = self.ref_track.currentData()
        if chosen == 255:
            if slot is None:
                if QtWidgets.QMessageBox.question(
                        self, "Which venue?",
                        "This lap is from %s, and the car has no venue by that "
                        "name%s.\n\nIt can still be uploaded, but it will be "
                        "stored as \"any venue\" and the car will compare "
                        "against it at every venue that has no reference of its "
                        "own.\n\nUpload it untagged?"
                        % (venue or "an unknown track",
                           "" if table else " (its venue table has not been "
                           "read - connect and it is asked for automatically)")
                ) != QtWidgets.QMessageBox.Yes:
                    return None
                return 255, "untagged: used where a venue has no reference of its own"
            return slot, ("tagged %s (slot %d), so the car uses it only there"
                          % (venue, slot))

        if slot is not None and slot != chosen:
            other = self.ref_track.currentText()
            if QtWidgets.QMessageBox.question(
                    self, "Venue does not match",
                    "This lap was driven at %s (slot %d), but the venue picker "
                    "says %s.\n\nThe car uses a reference only at the venue it "
                    "is tagged with, so tagging it %s would show a "
                    "confident delta there against a lap nobody drove there."
                    "\n\nSend it tagged %s anyway?"
                    % (venue, slot, other, other, other)
            ) != QtWidgets.QMessageBox.Yes:
                return None
        name = self.ref_track.currentText() if chosen != 255 else "any venue"
        return chosen, "tagged %s as asked" % name

    # ---- reference lap -----------------------------------------------------
    def _scan_references(self):
        """Re-read gui/reference_laps into the picker, keeping the selection.

        Keyed on the FILE name, not the name stored inside: two files can carry
        the same internal name, and a picker with two identical rows that do
        different things is worse than a slightly uglier label.
        """
        keep = self.ref_combo.currentData()
        was = self.ref
        self.references = {}
        self.ref_combo.blockSignals(True)
        self.ref_combo.clear()
        self.ref_combo.addItem("(no reference)", None)
        found = dict(paths.list_names("reference_laps", ".json"))
        for f, full in sorted(found.items()):
            # Re-read only what has changed. The popup rescans on every click
            # and a season's worth of saved laps is megabytes of JSON; stat is
            # cheap and a file that has not moved cannot have new contents.
            try:
                st = os.stat(full)
                stamp = (st.st_mtime, st.st_size)
            except OSError:
                continue
            hit = self._ref_cache.get(full)
            if hit is not None and hit[0] == stamp:
                ref = hit[1]
            else:
                ref = load_reference(full)
                self._ref_cache[full] = (stamp, ref)
            if ref is not None:
                self.references[f[:-5]] = ref
        # Laps loaded from outside the directory survive a rescan; dropping
        # them would silently reset the comparison to "(no reference)".
        for key, ref in self._extra_refs.items():
            self.references.setdefault(key, ref)
        for key in sorted(self.references):
            ref = self.references[key]
            label = "%s   %s   %s" % (key, lt.format_time(ref["lap_time_s"]),
                                      ref["track"])
            if ref["name"] != key:
                label += "   [%s]" % ref["name"]
            self.ref_combo.addItem(label, key)
        i = self.ref_combo.findData(keep) if keep else -1
        self.ref_combo.setCurrentIndex(max(0, i))
        self.ref_combo.blockSignals(False)
        # A file can be deleted while the GUI is open, so what is loaded must
        # follow where the picker ended up rather than be left dangling.
        want = self.ref_combo.currentData()
        self.ref = self.references.get(want) if want else None
        if self.ref is not was and was is not None:
            # The selected file was deleted or became unreadable while the GUI
            # was open. Nothing on screen would have shown that, so the full
            # handler runs and the ghost, the table row and the delta baseline
            # all go with it.
            self._ref_changed()

    def browse_reference(self):
        """Load a reference lap from an arbitrary path.

        For a lap someone sent over, or one kept beside a session rather than
        in the shared directory. Nothing is copied - the file stays where the
        user put it.
        """
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open reference lap", REFERENCE_DIR,
            "Reference lap (*.json);;All files (*)")
        if not path:
            return
        self.load_reference_file(path)

    def load_reference_file(self, path):
        """Adopt the reference lap at `path`. True if it was usable."""
        ref = load_reference(path)
        if ref is None:
            QtWidgets.QMessageBox.warning(
                self, "Not a reference lap",
                "%s carries no distance grid, so there is no way to line it "
                "up against a lap. A lap saved from this tab with \"Save lap "
                "as reference\" always has one."
                % os.path.basename(path))
            return False
        key = os.path.splitext(os.path.basename(path))[0]
        self._extra_refs[key] = ref
        self.references[key] = ref
        self.ref_combo.blockSignals(True)
        i = self.ref_combo.findData(key)
        if i < 0:
            self.ref_combo.addItem(
                "%s   %s   %s" % (key, lt.format_time(ref["lap_time_s"]),
                                  ref["track"]), key)
            i = self.ref_combo.count() - 1
        self.ref_combo.setCurrentIndex(i)
        self.ref_combo.blockSignals(False)
        self._ref_changed()
        return True

    def _ref_changed(self):
        """Adopt the picked reference and redraw everything that shows it."""
        key = self.ref_combo.currentData()
        self.ref = self.references.get(key) if key else None
        # Picking a reference is a statement about what to compare against, so
        # the delta row follows it. Both ways: clearing the reference must not
        # leave the delta row pointing at something that is no longer loaded.
        self.delta_combo.blockSignals(True)
        self.delta_combo.setCurrentIndex(1 if self.ref else 0)
        self.delta_combo.blockSignals(False)
        self._describe_reference()
        if self.laps:
            # The table gains or loses its "ref" row. The selection is put
            # back, because losing the laps you were looking at as a side
            # effect of picking a reference would be a silly way to lose your
            # place.
            sel = sorted({i.row() for i in self.table.selectedIndexes()})
            self._fill_table()
            self._select_rows(sel)
        self._replot()
        if self.ref and self.laps and not self._x_is_distance():
            self._say("the reference lap is indexed by distance - switch the "
                      "X axis to Lap distance to see it", 10000)

    def _select_rows(self, rows):
        """Re-select table rows after a rebuild, without clearing as it goes."""
        if not rows:
            return
        sm = self.table.selectionModel()
        mode = (QtCore.QItemSelectionModel.Select
                | QtCore.QItemSelectionModel.Rows)
        self.table.blockSignals(True)
        sm.clearSelection()
        for r in rows:
            if r < self.table.rowCount():
                sm.select(self.table.model().index(r, 0), mode)
        self.table.blockSignals(False)

    def _describe_reference(self):
        """One line about the loaded reference - and whether it is comparable.

        The warnings matter more than the description. A reference from another
        venue, or the other way round the same venue, overlays perfectly
        happily and is complete nonsense: the same numbers on the X axis,
        different pieces of tarmac. Nothing in the plot would show that, so it
        is said in words.
        """
        if not self.ref:
            self.ref_label.setText("")
            return
        r = self.ref
        bits = ["reference %s: %s at %s"
                % (r["name"], lt.format_time(r["lap_time_s"]), r["track"])]
        secs = [v for v in (r.get("sectors_s") or []) if v > 0]
        if secs:
            bits.append("sectors " + " / ".join("%.3f" % v for v in secs))
        bits.append("%d channels, %d points"
                    % (len(r["channels"]), len(r["distance_m"])))

        warn = []
        trk = (self.track.name if self.track is not None
               else self.track_combo.currentText())
        if r["track"] != trk:
            warn.append("it was recorded at %s, not %s - distance into the lap "
                        "is a different place on a different track, and the "
                        "reverse direction counts as different"
                        % (r["track"], trk))
        # The anchor check, which length_m cannot do: re-anchoring s=0 moves
        # where the centreline starts without changing how long it is, and
        # that silently invalidates the whole time-versus-distance curve.
        moved = anchor_moved_m(r, self.track)
        if moved is not None and moved > 2.0:
            warn.append("this track's s=0 has moved %.1f m since the "
                        "reference was saved, so its distance axis no longer "
                        "lines up - re-save it from %s"
                        % (moved, r.get("source_log") or "its source log"))
        if self.track is not None and r.get("length_m"):
            gap = abs(float(r["length_m"]) - self.track.length)
            if gap > 0.01 * self.track.length:
                warn.append("its lap is %.1f m and this one is %.1f m, %.1f%% "
                            "apart, so the two distance axes are not the same "
                            "axis" % (r["length_m"], self.track.length,
                                      100.0 * gap / self.track.length))
        self.ref_label.setText(
            "  |  ".join(bits)
            + ("    WARNING: " + "; ".join(warn) if warn else ""))
        self.ref_label.setStyleSheet(
            "color:#d08040;" if warn else "color:#90c8d8;")

    def _ref_series(self, name):
        """The reference's values for one channel, as (distance, converted).

        Converted here rather than by the caller because the reference stores
        raw channel values, exactly as the live tab's ghost does: a ghost in
        different units from the trace beside it is worse than no ghost.
        """
        if not self.ref:
            return None
        ys = self.ref["channels"].get(name)
        if not ys:
            return None
        return (np.asarray(self.ref["distance_m"], float),
                un.convert(name, np.asarray(ys, float)))

    def _ref_time(self, grid):
        """The reference's elapsed time on this lap's distance grid, or None.

        NaN outside the reference's own range rather than a clamped value: if
        the reference covers a shorter lap than this track, the end of the lap
        genuinely has nothing to compare against, and a flat line there would
        read as "dead even" for hundreds of metres.
        """
        if not self.ref:
            return None
        rd = np.asarray(self.ref["distance_m"], float)
        rt = np.asarray(self.ref["elapsed_s"], float)
        return np.interp(np.asarray(grid, float), rd, rt,
                         left=np.nan, right=np.nan)

    def _delta_vs_ref(self):
        """Is the delta row measuring against the reference?"""
        return bool(self.ref) and self.delta_combo.currentData() == "ref"

    def _say(self, text, ms=8000):
        """Status bar, when there is one. Harnesses build this widget alone."""
        try:
            self.window().statusBar().showMessage(text, ms)
        except Exception:
            pass

    def _derive_fused(self):
        """Run the IMU/GPS estimator and add its fused_* channels.

        One estimation stage, not the full staged schedule: measured on TLM004
        the two-stage version costs 8.7 s against 4.4 s and lands at the same
        15.6 m position accuracy, so the extra pass buys nothing here.

        Gyro scale is deliberately not estimated - it destabilises the filter
        (104 degrees of attitude error when released, against 0.78 with biases
        alone) and `fusion.calibrate_gyro_scale` measures it better anyway. The
        lever arm is not estimated either: released on TLM001_testbed_round2 it
        ran to 4.54 m, because the arm contributes ~20x less signal than the
        residual floor. It is a bench measurement, not a state - see
        `fusion_full.derive_channels`.
        """
        need = ("accelX", "accelY", "accelZ", "gyroX", "gyroY", "gyroZ",
                "latitude", "longitude", "speedMph", "heading")
        missing = [k for k in need if k not in self.raw]
        if missing:
            self.fuse_label.setText(
                "cannot fuse - this log has no " + ", ".join(missing))
            return

        self.fuse_btn.setEnabled(False)
        self.fuse_label.setText("estimating...")
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        QtWidgets.QApplication.processEvents()
        try:
            A = np.c_[self.raw["accelX"], self.raw["accelY"], self.raw["accelZ"]]
            G = np.c_[self.raw["gyroX"], self.raw["gyroY"], self.raw["gyroZ"]]
            lat, lon = self.raw["latitude"], self.raw["longitude"]
            spd, hdg = self.raw["speedMph"], self.raw["heading"]
            valid = (np.isfinite(lat) & np.isfinite(lon) & (lat != 0) & (lon != 0)
                     & np.isfinite(spd) & (spd >= 0) & (spd < 200.0)
                     & np.isfinite(hdg) & (hdg >= 0) & (hdg < 360.0))
            for j in range(3):
                valid &= ~flt.hampel_mask(A[:, j], window=11, sigmas=4.0)
                valid &= ~flt.hampel_mask(G[:, j], window=11, sigmas=4.0)
            # Use the loaded track's centreline for the origin when there is
            # one - see estimator.md section 2.1.
            tlat = tlon = None
            if self.s is not None and getattr(self.s, "lat", None) is not None:
                tlat, tlon = self.s.lat, self.s.lon
            # Start from a measured boot calibration: the gravity direction
            # and gyro bias from the stationary window, the mounting triad
            # from the driving, and which way the car first moved. Without it
            # the filter guesses the attitude from one sample at 8 mph and
            # takes yaw from the GPS course - which is the direction of
            # TRAVEL, so a car that reverses out of its pit box starts 180
            # degrees out.
            try:
                out, ekf, cal, warn = ff.derive_channels(
                    self.t, A, G, lat, lon, spd, hdg, valid,
                    track_lat=tlat, track_lon=tlon, boot="auto")
            except ValueError as exc:
                # No stationary window, or not enough driving to find the
                # triad. That is a property of the log, not an error - fuse it
                # the old way and say which one was used.
                out, ekf, cal, warn = ff.derive_channels(
                    self.t, A, G, lat, lon, spd, hdg, valid,
                    track_lat=tlat, track_lon=tlon)
                warn = list(warn) + ["no boot calibration (%s) - fell back to "
                                     "the in-flight attitude guess" % exc]
        except Exception as exc:                     # noqa: BLE001
            self.fuse_label.setText("fusion failed: %s" % exc)
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
            self.fuse_btn.setEnabled(True)

        self.fused = {k: v for k, v in out.items() if np.isfinite(v).any()}
        self._apply_filters()
        self._refresh_channel_list()
        gate = 100.0 * ekf.n_gated / max(ekf.n_updates + ekf.n_gated, 1)
        msg = ("fused %d channels - gyro scale %.2f counts/(deg/s), mount tilt "
               "%.1f deg, lever arm %.2f m, %.0f%% of fixes gated, %d recoveries"
               % (len(self.fused), abs(1.0 / cal.gyro_k),
                  np.degrees(np.arccos(min(1.0, abs(cal.up[2])))),
                  float(np.linalg.norm(ekf.r)), gate, ekf.n_recovered))
        boot = getattr(cal, "boot", None)
        if boot is not None:
            rev = sum(1 for sg in boot.segments if sg["sign"] < 0)
            msg += ("  |  boot cal: |g| %.3f m/s^2, gyro bias %s deg/s, "
                    "%d of %d motion segments in reverse"
                    % (boot.g_meas,
                       np.round(boot.gyro_bias / 65.5, 2).tolist(),
                       rev, len(boot.segments)))
        # Boot notes are informational, not warnings - they would bury a real
        # one under six lines of provenance.
        real = [w for w in warn if not w.startswith("boot: ")]
        if real:
            msg += "  |  WARNING: " + "; ".join(real)
        self.fuse_label.setText(msg)
        self._replot()

    def _refresh_channel_list(self):
        """Rebuild the channel list, keeping whatever was selected."""
        keep = {self._chan_name(i) for i in self.chan_list.selectedItems()}
        self.chan_list.blockSignals(True)
        self.chan_list.clear()
        for name in self.data:
            # The visible text carries the unit; the channel name lives in the
            # data role, because everything downstream indexes self.data by it
            # and must not see "accelX (g)".
            it = QtWidgets.QListWidgetItem(un.label(name))
            it.setData(QtCore.Qt.UserRole, name)
            self.chan_list.addItem(it)
        for r in range(self.chan_list.count()):
            if self._chan_name(self.chan_list.item(r)) in keep:
                self.chan_list.item(r).setSelected(True)
        self.chan_list.blockSignals(False)

    @staticmethod
    def _chan_name(item):
        return item.data(QtCore.Qt.UserRole) or item.text()

    def _apply_filters(self):
        """Re-derive self.data from the untouched self.raw."""
        self.data, report = flt.apply_filters(self.raw, self.settings,
                                              generic=self.generic)
        # Fused channels bypass the OUTLIER stages - the estimator has already
        # gated its own measurements, and re-rejecting its smooth output would
        # only punch holes in it. The LOW-PASS is a display choice and does
        # apply, because a fused trace sitting beside a smoothed raw one at a
        # different bandwidth reads as a broken estimator.
        smoothed, n_fused = flt.lowpass_fused(
            self.fused, self.settings, fs=flt.sample_rate(self.data))
        self.data.update(smoothed)
        if n_fused:
            report["low-pass %.1f Hz x%d (fused channels)"
                   % (self.settings.lowpass_hz,
                      self.settings.lowpass_passes)] = n_fused
        n = len(self.t) if self.t is not None else 0
        if report and n:
            parts = ["%s: %d (%.2f%%)" % (k, v, 100.0 * v / n)
                     for k, v in sorted(report.items(), key=lambda kv: -kv[1])]
            self.filter_label.setText("filtered - " + ";  ".join(parts))
        else:
            self.filter_label.setText(
                "no samples rejected" if n else "")

    def edit_filters(self):
        dlg = FilterDialog(self.settings, self)
        if dlg.exec() != QtWidgets.QDialog.Accepted:
            return
        self.settings = dlg.result_settings()
        if not self.raw:
            return
        self._apply_filters()
        self._draw_log_path()
        if self.track is not None:
            self.analyse()          # lap detection depends on the filtering
        else:
            self._replot()

    def _load_track_sectors(self):
        """Pull the selected track's saved sector boundaries into the boxes.

        Silent when the track has none: the 33/66 default is a reasonable
        starting split, and overwriting whatever the user has dialled in with
        it would be worse than leaving them alone.
        """
        name = self.track_combo.currentText()
        try:
            trk = lt.Track.load(name)
        except Exception:
            return
        bounds = trk.sector_bounds()
        if len(bounds) < 2 or trk.length <= 0:
            return
        for sb, v in zip((self.s1, self.s2), bounds[:2]):
            sb.blockSignals(True)
            sb.setValue(100.0 * v / trk.length)
            sb.blockSignals(False)
        self.window().statusBar().showMessage(
            "sectors for %s from its track file: %.1f m and %.1f m "
            "(%.1f%% / %.1f%%)" % (name, bounds[0], bounds[1],
                                   100.0 * bounds[0] / trk.length,
                                   100.0 * bounds[1] / trk.length), 8000)

    def analyse(self):
        if not self.rows:
            QtWidgets.QMessageBox.information(self, "No log", "Open a log first.")
            return
        name = self.track_combo.currentText()
        try:
            self.track = lt.Track.load(name)
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Track", f"Could not load: {exc}")
            return
        L = self.track.length
        self.track.set_sectors([L * self.s1.value() / 100.0,
                                L * self.s2.value() / 100.0])

        # The GPS's, or the phone's filter where its log has that.
        lat, lon, speed = phone_log.best_position(self.data)
        good = (np.isfinite(lat) & np.isfinite(lon) & (lat != 0) & (lon != 0)
                if lat is not None and lon is not None
                else np.zeros(len(self.t), bool))
        if good.sum() < 10:
            # No usable GPS: say so and leave the plots alone. Previously this
            # returned early and the user was left staring at a blank window
            # with no idea whether the file was empty or the analysis had just
            # given up.
            self.s = None
            self.laps = []
            self.table.setRowCount(0)
            self.x_combo.setCurrentIndex(0)
            self.window().statusBar().showMessage(
                f"Only {int(good.sum())} GPS fixes - no lap timing possible. "
                f"All {len(self.data)} channels are still plotted against "
                f"session time.", 12000)
            self._replot()
            return

        x, y = self.track.enu(lat, lon)
        x[~good] = np.nan
        y[~good] = np.nan
        self.s, self.lateral, _ = lt.project(self.track, x, y)
        # The speed goes along so this tab applies the car's rules at the line:
        # a slow crossing counts a lap, but not one that can be a best.
        self.laps = lt.find_laps(self.t, self.s, self.track,
                                 speed_mph=speed,
                                 lateral=self.lateral)
        # The reference's comparability depends on the track just loaded, so
        # the description is re-stated against it rather than against whatever
        # was selected when the reference was picked.
        self._describe_reference()
        self._fill_table()
        # Distance is the default once laps exist - it is the axis that makes
        # laps comparable. Fall back to session time only when there are no
        # laps to measure distance along, so the axis label never claims
        # something the plot is not showing.
        self.x_combo.setCurrentIndex(1 if self.laps else 0)
        self._replot()

    def _optimal_lap(self):
        """Sum of each sector's fastest, and which lap each came from.

        Only COMPLETE laps contribute. An out-lap joined half way reports 0 for
        the sectors it never crossed, and a zero would win every comparison and
        make the optimal lap shorter than anything that could be driven - the
        firmware sends 0 for exactly that reason, so the filter belongs here.

        Returns (total, [(seconds, lap_number), ...]) or (None, []) when any
        sector has no valid time at all; a partial sum is not an optimal lap and
        must not be shown as one.
        """
        complete = [l for l in self.laps if l["complete"]]
        if not complete:
            return None, []
        n = max(len(l["sectors"]) for l in complete)
        bests = []
        for i in range(n):
            cand = [(l["sectors"][i], l["number"]) for l in complete
                    if i < len(l["sectors"]) and l["sectors"][i] > 0.0
                    and l["sector_ok"][i]]
            if not cand:
                return None, []
            bests.append(min(cand))
        return sum(v for v, _k in bests), bests

    def _fill_table(self):
        best = min((l["lap_time"] for l in self.laps
                    if l["complete"] and l["record"]), default=None)
        opt, opt_parts = self._optimal_lap()
        # The reference row only means something beside laps to compare it
        # against: on a log with none, a lone italic row that is not a lap
        # would be the only thing in the table.
        ref_row = 1 if (self.ref and self.laps) else 0
        self.table.setRowCount(len(self.laps)
                               + (1 if opt is not None else 0) + ref_row)
        for r, lap in enumerate(self.laps):
            vals = [str(lap["number"]), lt.format_time(lap["lap_time"])]
            secs = lap["sectors"]
            for i in range(3):
                vals.append(lt.format_time(secs[i]) if i < len(secs) else "-")
            if best and lap["complete"] and lap["record"]:
                d = lap["lap_time"] - best
                vals.append("best" if d == 0 else f"{d:+.3f}")
            elif lap["complete"]:
                # Counted, but too slow over the line to time to the tenth.
                vals.append("slow at line")
            else:
                vals.append("incomplete")
            for c, text in enumerate(vals):
                item = QtWidgets.QTableWidgetItem(text)
                if (best and lap["complete"] and lap["record"]
                        and lap["lap_time"] == best):
                    f = item.font()
                    f.setBold(True)
                    item.setFont(f)
                self.table.setItem(r, c, item)

        # The optimal lap goes in the table rather than a label, so it lines up
        # under the sector columns it is made of and each cell can say which lap
        # that sector came from.
        if opt is not None:
            r = len(self.laps)
            vals = ["opt", lt.format_time(opt)]
            for v, k in opt_parts:
                vals.append("%s (L%d)" % (lt.format_time(v), k))
            while len(vals) < 5:
                vals.append("-")
            vals.append(signed_delta(opt - best) if best else "-")
            for c, text in enumerate(vals[:6]):
                item = QtWidgets.QTableWidgetItem(text)
                f = item.font()
                f.setItalic(True)
                item.setFont(f)
                item.setForeground(QtGui.QBrush(QtGui.QColor("#FFD60A")))
                # Not selectable: selecting it would ask _replot for a lap that
                # was never driven in one piece.
                item.setFlags(QtCore.Qt.ItemIsEnabled)
                self.table.setItem(r, c, item)

        # The reference lap sits in the same table as the laps it is being
        # compared against, under the same sector columns - which is the whole
        # point: "my S2 is three tenths off the reference" is read across one
        # row, not by holding two numbers in your head.
        if ref_row:
            r = len(self.laps) + (1 if opt is not None else 0)
            rt = float(self.ref["lap_time_s"])
            vals = ["ref", lt.format_time(rt)]
            rsec = list(self.ref.get("sectors_s") or [])
            for i in range(3):
                vals.append(lt.format_time(rsec[i])
                            if i < len(rsec) and rsec[i] > 0 else "-")
            # Signed against this log's best, so negative means the reference
            # is STILL quicker than anything driven today.
            vals.append(signed_delta(rt - best) if best else "-")
            tip = ("%s, saved at %s.\n\nDelta is the reference minus this "
                   "log's best lap: negative means the reference is still "
                   "quicker than anything in this session."
                   % (self.ref["name"], self.ref["track"]))
            for c, text in enumerate(vals[:6]):
                item = QtWidgets.QTableWidgetItem(text)
                f = item.font()
                f.setItalic(True)
                item.setFont(f)
                item.setForeground(QtGui.QBrush(QtGui.QColor(REF_COLOUR)))
                item.setToolTip(tip)
                # Not selectable, for the same reason the optimal row is not:
                # it is not a lap out of self.laps and _replot indexes that.
                item.setFlags(QtCore.Qt.ItemIsEnabled)
                self.table.setItem(r, c, item)

        self.table.resizeColumnsToContents()
        if not self.laps:
            self.window().statusBar().showMessage(
                "No complete laps found - check the track and that the log "
                "actually covers the circuit", 10000)
        else:
            msg = f"{len(self.laps)} laps, best {lt.format_time(best)}"
            if opt is not None and best:
                msg += (f", optimal {lt.format_time(opt)} "
                        f"({opt - best:+.3f} s)")
            if self.ref and best:
                rt = float(self.ref["lap_time_s"])
                msg += (", reference %s %s (%+.3f s)"
                        % (self.ref["name"], lt.format_time(rt), rt - best))
            self.window().statusBar().showMessage(msg, 10000)

    def _map_paths_changed(self, *_):
        for c in self.map_curves:
            c.setVisible(self.map_raw_cb.isChecked())
        for c in self.map_fused_curves:
            c.setVisible(self.map_fused_cb.isChecked())
        for c in self.log_curves:
            c.setVisible(self.map_log_cb.isChecked())

    def _draw_log_path(self, frame=False):
        """Draw the whole log's GPS path, and fit the map to it if asked."""
        for c in self.log_curves:
            self.map.plot.removeItem(c)
        self.log_curves = []
        path = whole_log_path(self.t, self.data)
        if path is None:
            return
        xs, ys = path
        line = self.map.plot.plot(
            xs, ys, pen=pg.mkPen(LOG_PATH_COLOUR, width=1.5),
            connect="finite", antialias=False)
        line.setZValue(-10)                 # above the tiles, below the laps
        self.log_curves.append(line)
        for i, symbol, colour in ((0, "o", "#30D158"), (-1, "s", "#FF453A")):
            mk = pg.ScatterPlotItem(
                [xs[i]], [ys[i]], size=11, symbol=symbol,
                brush=pg.mkBrush(colour), pen=pg.mkPen("#ffffff", width=1))
            mk.setZValue(10)
            self.map.plot.addItem(mk)
            self.log_curves.append(mk)
        self._map_paths_changed()
        if frame:
            self.map.frame_extent(np.nanmin(xs), np.nanmax(xs),
                                  np.nanmin(ys), np.nanmax(ys))

    def _add_fused_curve(self, lap, colour):
        """Draw one lap's fused path.

        Read from the log as recorded, not from the filtered channels: it is
        the car's own estimate being shown, and its 0,0 "no estimate" samples
        must not be smoothed into the path.
        """
        lat, lon = self.raw.get("fusedLat"), self.raw.get("fusedLon")
        if lat is None:
            lat, lon = self.fused.get("phoneLat"), self.fused.get("phoneLon")
        if lat is None or lon is None or len(lat) != len(self.t):
            return
        m = (lt.lap_slice(self.t, lap) & np.isfinite(lat) & np.isfinite(lon)
             & (lat != 0) & (lon != 0))
        if m.sum() < 2:
            return
        xs, ys = lonlat_to_meters_array(lon[m], lat[m])
        self.map_fused_curves.append(self.map.plot.plot(
            xs, ys, pen=pg.mkPen(colour, width=2, style=QtCore.Qt.DotLine),
            antialias=False))

    def _redraw_map(self, rows):
        """Show the selected laps on the satellite map, colour-matched.

        Uses the same palette index as the traces, so a feature seen in a
        channel can be found on the track.
        """
        for c in self.map_curves + self.map_fused_curves:
            self.map.plot.removeItem(c)
        self.map_curves = []
        self.map_fused_curves = []
        if self.ref_curve is not None:
            self.map.plot.removeItem(self.ref_curve)
            self.ref_curve = None
        self._clear_map_marks()
        self._map_laps = []
        if self.s is None or not self.laps:
            return
        lat = self.data.get("latitude")
        lon = self.data.get("longitude")
        if lat is None or lon is None:
            return
        allx, ally = [], []
        self._map_laps = []
        for n, r in enumerate(rows):
            if r >= len(self.laps):
                continue
            lap = self.laps[r]
            m = lt.lap_slice(self.t, lap) & np.isfinite(lat) & np.isfinite(lon)
            if m.sum() < 2:
                continue
            xs, ys = [], []
            for la, lo in zip(lat[m], lon[m]):
                mx, my = lonlat_to_meters(lo, la)
                xs.append(mx)
                ys.append(my)
            colour = PALETTE[n % len(PALETTE)]
            curve = self.map.plot.plot(
                xs, ys, pen=pg.mkPen(colour, width=2),
                antialias=False)
            self.map_curves.append(curve)
            self._add_fused_curve(lap, colour)
            # The palette index is assigned here and nowhere else, so the cursor
            # markers read it back from this list rather than recomputing it -
            # the two cannot drift out of step that way.
            self._map_laps.append((r, colour))
            allx += xs
            ally += ys

        self._map_paths_changed()

        # The reference's own racing line, where it saved lat/lon. Worth having
        # on the map for the reason the whole feature exists: a tenth lost in
        # a corner is usually a different line through it, and that is visible
        # here and nowhere else.
        #
        # Deliberately NOT included in the framing below. A reference from
        # another venue would otherwise zoom the map out to contain two tracks
        # thousands of kilometres apart; the warning line says what is wrong,
        # the map stays on the laps that were driven.
        if self.ref:
            rla = self.ref["channels"].get("latitude")
            rlo = self.ref["channels"].get("longitude")
            if rla and rlo and len(rla) == len(rlo):
                rx, ry = [], []
                for la, lo in zip(rla, rlo):
                    if not (np.isfinite(la) and np.isfinite(lo)) or not la:
                        continue
                    mx, my = lonlat_to_meters(float(lo), float(la))
                    rx.append(mx)
                    ry.append(my)
                if len(rx) > 2:
                    self.ref_curve = self.map.plot.plot(
                        rx, ry,
                        pen=pg.mkPen(REF_COLOUR, width=2,
                                     style=QtCore.Qt.DashLine),
                        antialias=False)

        if allx and not self._map_framed:
            pad = max(max(allx) - min(allx), max(ally) - min(ally)) * 0.15 + 50
            self.map.plot.setXRange(min(allx) - pad, max(allx) + pad, padding=0)
            self.map.plot.setYRange(min(ally) - pad, max(ally) + pad, padding=0)
            self.map.update_tiles()
            self._map_framed = True

    def save_reference_lap(self):
        """Store the selected lap so the live tab can overplot against it.

        Saved against distance into the lap, not time: that is the only axis on
        which two laps are comparable. Elapsed time is stored alongside so the
        live tab can place it on a time axis once it knows when the current lap
        began.
        """
        if not self.laps:
            QtWidgets.QMessageBox.information(
                self, "No laps", "Analyse a log with laps first.")
            return
        # The optimal-lap row is not selectable, so this cannot pick
        # it up - but these two index self.laps[] directly, and a
        # future extra row in the table should not be able to reach
        # them either.
        sel = [r for r in sorted({i.row() for i in
                                  self.table.selectedIndexes()})
               if r < len(self.laps)]
        if len(sel) != 1:
            QtWidgets.QMessageBox.information(
                self, "Select one lap",
                "Select exactly one lap in the table to save as the reference.")
            return
        lap = self.laps[sel[0]]
        L = self.track.length
        grid, tt = lt.time_vs_distance(self.t, self.s, lap, L)
        if grid is None:
            QtWidgets.QMessageBox.warning(
                self, "Unusable lap", "That lap has too few good samples.")
            return

        m = lt.lap_slice(self.t, lap)
        channels = {}
        for name, v in self.data.items():
            xs, ys = self.s[m], v[m]
            ok = np.isfinite(xs) & np.isfinite(ys)
            if ok.sum() < 3:
                continue
            order = np.argsort(xs[ok])
            # Per-channel precision: latitude and longitude need 7 decimals or
            # the saved line is an 11 m staircase. See REF_DECIMALS.
            dp = ref_decimals(name)
            channels[name] = [round(float(q), dp) for q in
                              np.interp(grid, xs[ok][order], ys[ok][order])]

        default = "%s_lap%d" % (self.track.name, lap["number"])
        name, ok = QtWidgets.QInputDialog.getText(
            self, "Save reference lap", "Name:", text=default)
        if not ok or not name.strip():
            return
        ref = {
            "name": name.strip(),
            "track": self.track.name,
            "lap_number": lap["number"],
            "lap_time_s": round(float(lap["lap_time"]), 3),
            "sectors_s": [round(float(v), 3) for v in lap["sectors"]],
            "length_m": round(float(L), 2),
            # Where s=0 sits on the centreline. The whole reference is measured
            # from this point, so if it moves the curve is meaningless - and
            # length_m does not notice, because re-anchoring changes where the
            # centreline starts, not how long it is.
            "anchor_lat": round(float(self.track.lat[0]), 7),
            "anchor_lon": round(float(self.track.lon[0]), 7),
            # So a reference can be rebuilt from the log later - after a change
            # like the coordinate precision above - without having to guess
            # which lap of which file produced it.
            "source_log": os.path.basename(self.log_path) if self.log_path
                          else "",
            "distance_m": [round(float(q), 2) for q in grid],
            "elapsed_s": [round(float(q), 4) for q in tt],
            "channels": channels,
        }
        os.makedirs(REFERENCE_DIR, exist_ok=True)
        path = os.path.join(REFERENCE_DIR, "%s.json" % ref["name"])
        with open(path, "w") as fh:
            json.dump(ref, fh)
        # Saved, so make it the loaded reference straight away: saving a lap
        # and then comparing against it is one gesture in practice, and having
        # to find it in the picker afterwards is just friction.
        self._scan_references()
        i = self.ref_combo.findData(os.path.splitext(
            os.path.basename(path))[0])
        if i >= 0:
            self.ref_combo.setCurrentIndex(i)      # fires _ref_changed
        self._say("saved reference lap %s (%s) -> %s, now loaded as the "
                  "comparison" % (lap["number"],
                                  lt.format_time(lap["lap_time"]),
                                  os.path.basename(path)), 10000)

    # ---- stacked plot rows -------------------------------------------------
    def _clear_rows(self):
        """Tear down the plot rows without spawning floating windows.

        hide() FIRST, and never setParent(None): in Qt a visible widget with no
        parent becomes a top-level window, so reparenting these to None turned
        every rebuild into a crop of stray windows containing the plots and
        their value boxes - one set per log opened, accumulating for the life of
        the session. removeWidget() detaches from the layout and deleteLater()
        frees it while the parent still owns it.
        """
        for r in self.plot_rows:
            sp = r.get("split")
            if sp is not None:
                sp.hide()
                self.plot_grid.removeWidget(sp)
                sp.deleteLater()
        self.plot_rows = []

    def _add_row(self, label, units=None):
        pw = pg.PlotWidget()
        try:                      # same OpenGL path as the live tab
            pw.useOpenGL(True)
        except Exception:
            pass
        pi = un.plain_axes(pw.getPlotItem())
        pi.showGrid(x=True, y=True, alpha=0.25)
        pi.setLabel("left", label, units=units)
        pw.setMinimumHeight(150)
        if self.plot_rows:        # one X axis for the whole stack
            pi.setXLink(self.plot_rows[0]["pi"])

        cursor = pg.InfiniteLine(
            angle=90, movable=False,
            pen=pg.mkPen("#ffffff", width=1, style=QtCore.Qt.DashLine))
        cursor.setVisible(False)
        pi.addItem(cursor, ignoreBounds=True)

        box = QtWidgets.QListWidget()
        box.setMinimumWidth(60)
        box.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)

        # Each row is its own splitter so the value column can be dragged
        # live. The rows are kept in step with each other below, so one drag
        # resizes the whole stack and the boxes stay aligned with their plots.
        sp = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        sp.addWidget(pw)
        sp.addWidget(box)
        sp.setStretchFactor(0, 1)
        sp.setStretchFactor(1, 0)
        sp.setChildrenCollapsible(False)
        sp.setSizes(list(self._value_split))
        sp.splitterMoved.connect(
            lambda _pos, _idx, _sp=sp: self._sync_value_width(_sp))

        row = {"name": label, "plot": pw, "pi": pi, "cursor": cursor,
               "values": box, "series": [], "split": sp}
        n = len(self.plot_rows)
        self.plot_grid.addWidget(sp, n, 0)
        pw.scene().sigMouseClicked.connect(
            lambda ev, _pi=pi: self._on_plot_click(ev, _pi))
        self.plot_rows.append(row)
        return row

    def _sync_value_width(self, source):
        """One drag resizes every row, so plots and value boxes stay aligned."""
        sizes = source.sizes()
        if len(sizes) != 2 or sizes[1] <= 0:
            return
        self._value_split = sizes
        if self._syncing:
            return
        self._syncing = True
        try:
            for r in self.plot_rows:
                sp = r.get("split")
                if sp is not None and sp is not source and sp.sizes() != sizes:
                    sp.setSizes(sizes)
        finally:
            self._syncing = False

    def _on_plot_click(self, ev, pi):
        """A click anywhere drops a cursor on every row at the same X."""
        pos = ev.scenePos()
        if not pi.sceneBoundingRect().contains(pos):
            return
        self.set_cursor(pi.vb.mapSceneToView(pos).x())

    def set_cursor(self, x):
        """Place the cursor at X on every row and read each series there."""
        self.cursor_x = x
        self._mark_map(x)
        unit = "m" if self._x_is_distance() else "s"
        for r in self.plot_rows:
            r["cursor"].setPos(x)
            r["cursor"].setVisible(True)
            box = r["values"]
            box.clear()
            head = QtWidgets.QListWidgetItem("@ %.1f %s" % (x, unit))
            f = head.font()
            f.setBold(True)
            head.setFont(f)
            box.addItem(head)
            for label, xs, ys, colour in r["series"]:
                v = self._value_at(xs, ys, x)
                item = QtWidgets.QListWidgetItem(
                    "%s  %s" % (label, "--" if v is None else "%.3f" % v))
                item.setForeground(pg.mkColor(colour))
                box.addItem(item)

    def _clear_map_marks(self):
        for mk in self.map_marks:
            self.map.plot.removeItem(mk)
        self.map_marks = []

    def _mark_map(self, x):
        """Put the clicked point on the map, one marker per plotted lap.

        In distance mode every selected lap has a point at the same distance
        into the lap, so there is one marker per lap and each takes that lap's
        trace colour - the whole point being to see where on the track the laps
        differ. In time mode there is a single series and so a single marker.

        Positions come from the same lat/lon the map trace was drawn from, by
        nearest sample rather than interpolation: at 20 Hz the nearest sample is
        within half a metre, and interpolating across the no-fix sentinel would
        put a marker in the sea.
        """
        self._clear_map_marks()
        lat = self.data.get("latitude")
        lon = self.data.get("longitude")
        if lat is None or lon is None or x is None:
            return
        ok = np.isfinite(lat) & np.isfinite(lon) & (lat != 0) & (lon != 0)

        marks = []                            # (index, colour)
        if self._x_is_distance() and self.s is not None:
            for r, colour in self._map_laps:
                if r >= len(self.laps):
                    continue
                m = lt.lap_slice(self.t, self.laps[r]) & ok & np.isfinite(self.s)
                k = np.where(m)[0]
                if not len(k):
                    continue
                j = k[int(np.argmin(np.abs(self.s[k] - x)))]
                # Outside this lap's distance range the lap simply has no point
                # there; a marker clamped to the nearest end would be a lie.
                if abs(self.s[j] - x) > 25.0:
                    continue
                marks.append((j, colour))
            # Where the reference lap was at this same distance. Same distance,
            # two places on the tarmac - that is the comparison.
            rp = self._ref_position(x)
            if rp is not None:
                mx, my = rp
                mk = pg.ScatterPlotItem(
                    [mx], [my], size=14, symbol="s",
                    brush=pg.mkBrush(REF_COLOUR),
                    pen=pg.mkPen("#303030", width=2))
                mk.setZValue(20)
                self.map.plot.addItem(mk)
                self.map_marks.append(mk)
        else:
            k = np.where(ok)[0]
            if len(k):
                j = k[int(np.argmin(np.abs(self.t[k] - x)))]
                if abs(self.t[j] - x) < 2.0:
                    marks.append((j, PALETTE[0]))

        for j, colour in marks:
            mx, my = lonlat_to_meters(float(lon[j]), float(lat[j]))
            mk = pg.ScatterPlotItem(
                [mx], [my], size=14, symbol="o",
                brush=pg.mkBrush(colour),
                # A white ring, because the lap colours were chosen to read
                # against a dark plot background and several of them vanish
                # into satellite imagery without it.
                pen=pg.mkPen("#ffffff", width=2))
            mk.setZValue(20)
            self.map.plot.addItem(mk)
            self.map_marks.append(mk)

    def _ref_position(self, x):
        """The reference lap's map position at distance x, or None.

        Nearest stored point rather than interpolation, for the same reason the
        driven marks use the nearest sample: the saved grid is about a metre
        and a half apart, while interpolating across a dropped fix would place
        the marker somewhere the car never was.
        """
        if not self.ref or x is None:
            return None
        rla = self.ref["channels"].get("latitude")
        rlo = self.ref["channels"].get("longitude")
        if not rla or not rlo:
            return None
        d = np.asarray(self.ref["distance_m"], float)
        la = np.asarray(rla, float)
        lo = np.asarray(rlo, float)
        ok = np.isfinite(d) & np.isfinite(la) & np.isfinite(lo) & (la != 0)
        k = np.flatnonzero(ok)
        if not k.size:
            return None
        j = k[int(np.argmin(np.abs(d[k] - x)))]
        if abs(d[j] - x) > 25.0:
            return None
        return lonlat_to_meters(float(lo[j]), float(la[j]))

    @staticmethod
    def _value_at(xs, ys, x):
        """Interpolate a series at x, ignoring gaps and unsorted samples."""
        xs = np.asarray(xs, float)
        ys = np.asarray(ys, float)
        m = np.isfinite(xs) & np.isfinite(ys)
        if m.sum() < 2:
            return None
        xf, yf = xs[m], ys[m]
        order = np.argsort(xf)
        xf, yf = xf[order], yf[order]
        if x < xf[0] or x > xf[-1]:
            return None          # outside this series - do not invent a value
        return float(np.interp(x, xf, yf))

    def _x_is_distance(self):
        return (self.x_combo.currentIndex() == 1
                and bool(self.laps) and self.s is not None)

    def _replot(self):
        """Draw the selected channels, one stacked row each, delta last.

        Session-time mode plots the whole log and needs neither a track nor a
        GPS fix, so a file can always be inspected. Lap-distance mode appears
        only once laps have actually been found.
        """
        self._clear_rows()
        if self.rows is None:
            return

        channels = [self._chan_name(i) for i in self.chan_list.selectedItems()]
        by_distance = self._x_is_distance()

        sel = sorted({i.row() for i in self.table.selectedIndexes()})
        if not sel:
            sel = list(range(min(3, len(self.laps))))
        self._redraw_map(sel)

        xlabel = ("distance into lap", "m") if by_distance else ("session time", "s")

        if not by_distance:
            for name in channels:
                row = self._add_row(un.axis_label(name),
                                    units=un.unit(name))
                colour = PALETTE[0]
                ys = un.convert(name, self.data[name])
                row["pi"].plot(self.t, ys,
                               pen=pg.mkPen(colour, width=2),
                               connect="finite", antialias=False)
                row["series"].append((un.label(name), self.t, ys, colour))
                for lap in self.laps:
                    row["pi"].addLine(
                        x=lap["t_start"],
                        pen=pg.mkPen("#808080", style=QtCore.Qt.DashLine))
            if self.plot_rows:
                self.plot_rows[-1]["pi"].setLabel("bottom", *xlabel)
            if self.cursor_x is not None and self.plot_rows:
                self.set_cursor(self.cursor_x)
            return

        # ---- per-lap, against distance into the lap
        L = self.track.length
        complete = [l for l in self.laps if l["complete"] and l["record"]]
        fastest = min(complete, key=lambda l: l["lap_time"], default=None)
        fast_time = None
        if fastest is not None:
            _g, fast_time = lt.time_vs_distance(self.t, self.s, fastest, L)

        # The delta baseline. Named in the row label, so there is never a
        # "delta" on screen whose baseline has to be guessed.
        grid0 = np.linspace(0.0, L, 500)
        if self._delta_vs_ref():
            base_time = self._ref_time(grid0)
            base_label = "delta to ref %s" % self.ref["name"]
            if base_time is None or not np.isfinite(base_time).any():
                base_time = None
                self._say("the reference covers none of this lap's distance "
                          "range - nothing to measure against", 10000)
        else:
            base_time = fast_time
            base_label = ("delta to lap %d" % fastest["number"]
                          if fastest is not None else "delta to best")

        for name in channels:
            row = self._add_row(un.axis_label(name),
                                units=un.unit(name))
            for n, r in enumerate(sel):
                if r >= len(self.laps):
                    continue
                lap = self.laps[r]
                m = lt.lap_slice(self.t, lap)
                if m.sum() < 3:
                    continue
                colour = PALETTE[n % len(PALETTE)]
                xs, ys = self.s[m], un.convert(name, self.data[name])[m]
                row["pi"].plot(xs, ys, pen=pg.mkPen(colour, width=2),
                               connect="finite", antialias=False)
                row["series"].append(("lap %d" % lap["number"], xs, ys, colour))

            # The reference, on the same axes and in the same display units as
            # the laps it is beside. Thin and dashed: it is the thing being
            # compared against, not another lap out of this log.
            rs = self._ref_series(name)
            if rs is not None:
                rx, ry = rs
                row["pi"].plot(rx, ry,
                               pen=pg.mkPen(REF_COLOUR, width=1,
                                            style=QtCore.Qt.DashLine),
                               connect="finite", antialias=False)
                row["series"].append(("ref %s" % self.ref["name"],
                                      rx, ry, REF_COLOUR))
            elif self.ref:
                # Said once per row rather than silently: a reference saved
                # before the estimator existed has no fused_* channels, and an
                # absent ghost otherwise looks like a bug.
                self._say("the reference %s has no %s channel"
                          % (self.ref["name"], name), 6000)

        # Delta is always the bottom row, so the stack reads "here are the
        # channels, and here is what they cost you".
        drow = self._add_row(base_label, units="s")
        drow["pi"].addLine(y=0.0, pen=pg.mkPen("#606060"))
        for n, r in enumerate(sel):
            if r >= len(self.laps):
                continue
            lap = self.laps[r]
            grid, tt = lt.time_vs_distance(self.t, self.s, lap, L)
            if grid is None or base_time is None:
                continue
            colour = PALETTE[n % len(PALETTE)]
            # The baseline is sampled on grid0, which time_vs_distance also
            # produces for a lap of this track - but it is re-sampled onto the
            # lap's own grid rather than assumed equal, so a future change to
            # the grid size cannot silently misalign the two.
            base_on_grid = (base_time if len(grid) == len(base_time)
                            else np.interp(grid, grid0, base_time))
            d = lt.delta_to_reference(grid, tt, base_on_grid)
            drow["pi"].plot(grid, d, pen=pg.mkPen(colour, width=2),
                            connect="finite", antialias=False)
            drow["series"].append(("lap %d" % lap["number"], grid, d, colour))

        # With the log's own best as the baseline, the reference's delta is
        # worth drawing too: it is where the saved lap was quicker than
        # anything today, which is the question a reference gets loaded to
        # answer. Against the reference baseline it would be a flat zero.
        if self.ref and not self._delta_vs_ref() and base_time is not None:
            rd = self._ref_time(grid0)
            if rd is not None and np.isfinite(rd).any():
                d = lt.delta_to_reference(grid0, rd, base_time)
                drow["pi"].plot(grid0, d,
                                pen=pg.mkPen(REF_COLOUR, width=1,
                                             style=QtCore.Qt.DashLine),
                                connect="finite", antialias=False)
                drow["series"].append(("ref %s" % self.ref["name"],
                                       grid0, d, REF_COLOUR))

        for r in self.plot_rows:
            for bnd in self.track.sectors[1:]:
                r["pi"].addLine(x=bnd, pen=pg.mkPen("#808080",
                                                    style=QtCore.Qt.DashLine))
        self.plot_rows[-1]["pi"].setLabel("bottom", *xlabel)
        if self.cursor_x is not None:
            self.set_cursor(self.cursor_x)


class AnalysisWindow(QtWidgets.QMainWindow):
    """Everything in one window: live telemetry, the card, and analysis.

    Replaces the old startup mode dialog. Switching modes mid-session is normal
    - come in from a session, browse the card, analyse a log, go back out live -
    and a modal choice at launch made that a restart.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("tsl_daq")
        # The size we would LIKE, clamped to the screen we are opening on.
        # availableGeometry() is the desktop minus the taskbar, and the margin
        # covers the window frame and title bar, which are outside the size
        # asked for here. Without this, 1500x860 opens off the bottom of a
        # 1366x768 laptop; the controls column scrolls (see
        # TelemetryWindow._build_ui) so a short window is usable rather than
        # merely small.
        want = QtCore.QSize(1500, 860)
        screen = QtGui.QGuiApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            want.setWidth(min(want.width(), avail.width() - 40))
            want.setHeight(min(want.height(), avail.height() - 60))
        self.resize(want)

        from telemetry_gui import TelemetryWindow

        tabs = QtWidgets.QTabWidget()
        # TelemetryWindow is itself a QMainWindow; nesting it keeps its own
        # status bar and toolbar wiring intact, which is far less invasive than
        # pulling its central widget out.
        self.live = TelemetryWindow()
        self.browser = SdBrowser()
        self.analysis = LapAnalysis()
        # The Device tab drives the live tab's connection, so it needs a handle
        # on it. Set after construction rather than passed in, to keep SdBrowser
        # usable on its own.
        self.browser.live = self.live
        # Each side can veto the other, and each tells the other when its own
        # state changes, so neither offers a connect that cannot succeed.
        self.live.port_guard = self.browser.live_guard
        self.live.conn_changed = self.browser._sync_conn
        self.browser._sync_conn()
        from estimator_tab import EstimatorSetup
        self.estimator = EstimatorSetup()
        self.estimator.live = self.live
        self.estimator.browser = self.browser
        # Lap Analysis uploads a reference lap through the Estimator tab's
        # connection rather than opening its own.
        self.analysis.estimator = self.estimator
        from track_edit import TrackEditor
        self.tracks = TrackEditor()
        # The Track Editor is the only tab that creates, renames and deletes
        # venues; the others build their lists once. Same arrangement as
        # conn_changed above - whoever owns the tabs wires them together.
        self.tracks.tracks_changed = self._tracks_changed
        # Same rule as Lap Analysis: one tab owns the port, the others borrow it.
        self.tracks.estimator = self.estimator
        # The rocket's ground station: same frame format, same map and plots,
        # different vehicle. It keeps its own serial connection and is
        # deliberately NOT wired into port_guard / conn_changed - those exist
        # so the car's three tabs do not fight over one port, and the rocket
        # receiver is a different board on a different port entirely.
        from rocket_tab import RocketTelemetryWindow
        self.rocket = RocketTelemetryWindow()
        tabs.addTab(self.live, "Live Telemetry")
        # The Device tab: card files on the left, the two radios on the right,
        # both through the one file-access connection.
        from radio_panel import RadioPanel
        self.radios = RadioPanel(self.browser)
        device = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        device.addWidget(self.browser)
        device.addWidget(self.radios)
        device.setStretchFactor(0, 1)
        device.setStretchFactor(1, 1)
        tabs.addTab(device, "Device")
        tabs.addTab(self.analysis, "Lap Analysis")
        tabs.addTab(self.tracks, "Track Editor")
        tabs.addTab(self.estimator, "Estimator Setup")
        tabs.addTab(self.rocket, "Rocket Telemetry")
        # Three things now want the one serial port, so each refreshes the
        # others' view of it. Without this the Estimator tab would offer a
        # Connect that cannot succeed while the live tab holds the port.
        tabs.currentChanged.connect(lambda _i: self.estimator._sync_conn())
        self.tabs = tabs
        self.setCentralWidget(tabs)
        self.statusBar().showMessage("Ready")

    def _tracks_changed(self):
        """A venue was created, renamed or deleted in the Track Editor."""
        lost = self.analysis.reload_tracks()
        lost_live = self.live.reload_tracks()
        if lost:
            self.statusBar().showMessage(
                "%r is gone - Lap Analysis now reads %r, which is NOT what "
                "the laps on screen were timed against. Re-analyse."
                % (lost, self.analysis.track_combo.currentText()), 15000)
        elif lost_live:
            self.statusBar().showMessage(
                "%r is gone - the Live tab has no centreline now, so "
                "distance into lap falls back to the car's own" % lost_live,
                15000)

    def closeEvent(self, event):
        self.estimator.closeEvent(event)
        self.browser.closeEvent(event)
        try:
            self.live.close()
        except Exception:
            pass
        super().closeEvent(event)
