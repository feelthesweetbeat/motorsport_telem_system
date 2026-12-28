# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Estimator setup: measure the car's calibration from a log, then upload it.

The division of labour this tab exists to serve is the one in estimator.md: the
PC measures the constants, the car tracks only what drifts. Until now those
constants were edited into the firmware by hand and reflashed, which meant a
recalibration was a laptop-and-USB-cable job in the paddock. Now they go over
the radio.

What it does, left to right:

1. Load a CSV log, the same ones Lap Analysis reads.
2. Run the PC estimator over it and derive a full parameter set.
3. Let any of it be overridden - the lever arm in particular, which driving
   provably cannot measure (estimator.md 7.1) and a tape measure can.
4. Compare the 24-state PC filter against the 6-state car filter on that same
   log, so there is a number behind "is the car's answer good enough".
5. Upload, and optionally persist to the card so it survives a power cycle.

ONE DIRECTION ONLY, on the wire and in this file: every matrix is counts -> SI.
`turntable.py` fits the other way round (SI -> counts), so its results are
inverted HERE, once, before they go anywhere near the car.
"""

import math
import os

import numpy as np
import serial
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets

import pyqtgraph as pg

import boot_cal as bcal
import filters as flt
import fusion as fz
import fusion_full as ff
import laptiming as lt
import serialport
import paths
import units as un
from telemetry_gui import load_log, parse_line, FIELDS, PALETTE


BIN_SYNC = bytes([0xA5, 0x5A])


def strip_frames(buf: bytearray):
    """Pull binary telemetry frames out of a byte stream, return (text, rest).

    Reading this port with readline() does NOT work, and the failure is subtle
    enough to be worth spelling out: telemetry frames share the wire with the
    text replies, a frame's payload can contain any byte including 0x0A, and
    readline() stops there. The result is a text line chopped in half with
    binary spliced into it - which looks exactly like a truncated reply from the
    car. It cost real time here chasing a "CAL MG line that stops after two
    values" which was, on the wire, complete at all 116 bytes.

    Frames are self-delimiting: sync, then a length byte covering everything up
    to the CRC. Anything not inside a frame is text.

    The CRC is CHECKED before a frame is skipped, and that is not belt and
    braces. The sync word is two high bytes that ASCII cannot contain, but a
    frame's own PAYLOAD can contain them - and treating a false sync as a frame
    start skips a wrong number of bytes, which eats whatever text follows. That
    is exactly how three of ten CAL uploads appeared to get no reply at all.
    """
    text = bytearray()
    frames = 0
    i = 0
    n = len(buf)
    while i < n:
        if buf[i] == 0xA5 and i + 1 < n and buf[i + 1] == 0x5A:
            if i + 3 > n:
                break                      # length byte has not arrived
            end = i + 3 + buf[i + 2] + 2   # len byte + payload + CRC16
            if end > n:
                break                      # frame has not fully arrived yet
            body = bytes(buf[i + 2:end - 2])
            want = buf[end - 2] | (buf[end - 1] << 8)
            if crc16(body) == want:
                i = end
                frames += 1
                continue
            # Not a frame after all - a payload byte pair that looked like one.
            # Fall through and treat this byte as text.
        if buf[i] == 0xA5 and i + 1 >= n:
            break                          # a sync word straddling the edge
        # Only printable ASCII, tab, CR and LF can belong to a reply. Anything
        # else is frame debris - from a read that started mid-frame, say - and
        # dropping it RESYNCHRONISES instead of splicing rubbish into a line.
        b = buf[i]
        if b == 0x09 or b == 0x0A or b == 0x0D or 0x20 <= b <= 0x7E:
            text.append(b)
        i += 1
    return bytes(text), bytearray(buf[i:]), frames


class LineReader:
    """Keeps framing locked across a whole connection and yields text lines.

    The buffer is persistent on purpose. Flushing the port between commands -
    the obvious way to "start clean" - leaves the next read starting in the
    middle of a telemetry frame, so framing is lost exactly when it matters and
    binary debris gets spliced onto the front of the reply. Measured: five of
    ten CAL uploads appeared to fail that way, every one of which the car had
    actually acknowledged.
    """

    def __init__(self):
        self._buf = bytearray()
        self._pending = ""
        # Framing is not established until a frame's CRC has actually checked
        # out. Opening the port drops the reader into the middle of whatever
        # frame was in flight, and the debris before the next sync is
        # indistinguishable from text - which ate the FIRST line of the first
        # CAL? dump after every connect, once in twelve tries being the measured
        # rate. Commands wait for this.
        self.synced = False

    def feed(self, chunk):
        if chunk:
            self._buf += chunk
        text, self._buf, frames = strip_frames(self._buf)
        if frames:
            self.synced = True
        if not text:
            return []
        self._pending += text.decode("ascii", "replace")
        parts = self._pending.split("\n")
        self._pending = parts[-1]
        return [p.strip() for p in parts[:-1] if p.strip()]


def crc16(data: bytes, seed: int = 0xFFFF) -> int:
    """CRC16-CCITT, matching the firmware's crc16() and crc16_upd().

    The seed makes it resumable, which a track upload needs: 150 separate PT
    lines carry one CRC over the whole payload, because a per-line check cannot
    notice a line that never arrived or two that arrived out of order. Default
    0xFFFF, so every existing caller is unchanged.
    """
    crc = seed
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# Parameter groups, in the order they are shown and sent. `n` is the value count
# the firmware expects for that key - a mismatch is refused there, so it is
# enforced here too rather than discovered over the radio.
GROUPS = [
    ("MG", 9, "gyro matrix, counts -> rad/s, row major"),
    ("TA", 9, "accel matrix, counts -> m/s^2, row major"),
    ("BG", 3, "gyro bias, counts"),
    ("BA", 3, "accel bias, counts"),
    ("FWD", 3, "mount triad: forward, in IMU axes"),
    ("LAT", 3, "mount triad: left, in IMU axes"),
    ("UP", 3, "mount triad: up, in IMU axes"),
    ("R", 3, "centre of mass -> IMU (fwd, left, up), metres"),
    ("LAG", 1, "GPS latency, s"),
    ("SIG", 3, "sigma: position m, speed m/s, course deg"),
]
GROUP_N = dict((k, n) for k, n, _d in GROUPS)


# The firmware's compiled mount triad, from
# sample_logs/TLM001_testbed_round2.CSV. These MUST match the FUSE_FWD_*,
# FUSE_LAT_* and FUSE_UP_* defines in tsl_daq_tlm_hud.ino: the tab shows them as
# "default" before an estimation run, and an identity triad here - which is what
# this used to carry - makes the tab claim the car is at a default it has never
# held. Caught by reading the car back after CAL DEFAULTS and finding three
# groups that "differed" from a default that only existed on the PC.
FW_FWD = [0.517706, -0.817002, -0.253946]
FW_LAT = [0.855396, 0.500065, 0.135026]
FW_UP = [0.016674, -0.287128, 0.957747]

# The measured accelerometer scale and bias, which are also compiled into the
# firmware as FUSE_ACCEL_* - from sample_logs/TLM002_accel_cal.CSV via
# accel_cal.py. 8257.3 / 8236.0 / 8238.3 counts per g, which is +0.80 / +0.54 /
# +0.57 percent on the datasheet 8192 and differs between axes by 0.26%.
#
# Same rule as the triad above: these MUST match the firmware, because the tab
# labels them "default" and a mismatch makes it claim a default the car has
# never held.
FW_TA_DIAG = [0.00118763397, 0.00119070544, 0.00119037301]   # m/s^2 per count
FW_BA = [85.2339983, -63.5850514, -113.507565]               # counts


def defaults():
    """The firmware's compiled defaults, so the tab can show them before a run."""
    g = fz.DEG / fz.GYRO_LSB_PER_DPS
    return {
        "MG": list((np.eye(3) * g).ravel()),
        "TA": list(np.diag(FW_TA_DIAG).ravel()),
        "BG": [0.0, 0.0, 0.0],
        "BA": list(FW_BA),
        "FWD": list(FW_FWD),
        "LAT": list(FW_LAT),
        "UP": list(FW_UP),
        "R": [0.0, 0.0, 0.0],
        "LAG": [0.22],
        "SIG": [0.30, 0.10, 5.0],
    }


def params_from_log(t, accel, gyro, lat, lon, speed_mph, heading, valid,
                    imu_utc=None, gps_time=None):
    """Derive every firmware parameter a DRIVE can measure, plus notes.

    Returns (params, notes, measured). `notes` says where each number came from
    and, more usefully, which ones a drive cannot determine - those come back at
    their defaults with a note saying so, rather than at a confident wrong
    value. `measured` is the set that genuinely moved, so the table can label a
    deliberate non-measurement as a default instead of dressing it up.
    """
    p = defaults()
    notes = {}
    measured = set()

    cal = fz.calibrate(t, accel, gyro, speed_mph, heading, valid)
    if not getattr(cal, "ok", False) and not np.any(cal.up != [0, 0, 1]):
        notes["FWD"] = "calibration failed - defaults left in place"
        return p, notes, measured

    p["FWD"] = [float(x) for x in cal.fwd]
    p["LAT"] = [float(x) for x in cal.lat]
    p["UP"] = [float(x) for x in cal.up]
    tilt = math.degrees(math.acos(min(1.0, abs(float(cal.up[2])))))
    measured |= {"FWD", "LAT", "UP"}
    notes["FWD"] = "from the log: %.1f deg of mount tilt" % tilt
    notes["LAT"] = "right-handed with FWD and UP"
    notes["UP"] = "gravity while still"

    # Gyro scale. A drive gives ONE number - the scale about the axis it turns
    # about - so it goes on the diagonal. Cross-axis terms stay zero and need a
    # turntable; that is not a shortcoming of this fit, it is what a car that
    # only ever yaws can tell you.
    k = abs(1.0 / cal.gyro_k) if cal.gyro_k else fz.GYRO_LSB_PER_DPS
    p["MG"] = list((np.eye(3) * (fz.DEG / k)).ravel())
    measured.add("MG")
    notes["MG"] = ("lap-integral scale %.2f counts/(deg/s); diagonal only - "
                   "cross-axis terms need a turntable" % k)

    # Accel scale: gravity at rest against the datasheet.
    still = valid & (speed_mph < 1.0)
    if still.sum() > 50:
        gmag = float(np.median(np.linalg.norm(accel[still], axis=1)))
        lsb = gmag / 1.0
        p["TA"] = list((np.eye(3) * (fz.G0 / lsb)).ravel())
        measured |= {"TA", "BG"}
        notes["TA"] = ("|a| at rest %.0f counts = %.4f g; diagonal only"
                       % (gmag, gmag / fz.ACCEL_LSB_PER_G))
        p["BG"] = [float(x) for x in cal.gyro_bias]
        notes["BG"] = "mean over %d still samples" % int(still.sum())
    else:
        notes["TA"] = "no still samples in this log - default kept"
        notes["BG"] = "no still samples in this log - default kept"

    # Accel bias in COUNTS is not separable from mount tilt on a drive: both put
    # a constant into the horizontal channels. The car measures the combination
    # itself in its boot still window, which is the right place for it.
    notes["BA"] = ("left at zero on purpose: indistinguishable from mount tilt "
                   "here, and the car measures the sum at boot")

    notes["R"] = ("left at zero: driving cannot measure it (SNR ~0.06, see "
                  "estimator.md 7.1). OVERRIDE THIS with a tape measure.")

    # GPS latency, if the log carries both clocks.
    if imu_utc is not None and gps_time is not None:
        sec = _nmea_seconds(gps_time)
        m = valid & np.isfinite(imu_utc) & np.isfinite(sec) & (imu_utc > 0)
        if m.sum() > 100:
            d = imu_utc[m] - sec[m]
            d = d[np.abs(d - np.median(d)) < 1.0]
            if len(d) > 50:
                measured.add("LAG")
                p["LAG"] = [float(np.median(d))]
                notes["LAG"] = ("measured: imuSampleUtc - gpsFixTime, median "
                                "%.3f s, sd %.3f over %d samples"
                                % (np.median(d), np.std(d), len(d)))
    notes.setdefault("LAG", "default kept - this log has no paired clocks")

    # Position sigma from the receiver's own scatter while stationary.
    sig = list(p["SIG"])
    if still.sum() > 100:
        e, n = ff.ll_to_enu(lat, lon, float(np.median(lat[still])),
                            float(np.median(lon[still])))
        d = np.hypot(np.diff(e[still]), np.diff(n[still]))
        d = d[d > 0]
        if len(d) > 50:
            measured.add("SIG")
            sig[0] = float(np.median(d))
            notes["SIG"] = ("position sigma from %.2f m median scatter between "
                            "consecutive fixes at rest" % sig[0])
    p["SIG"] = sig
    notes.setdefault("SIG", "defaults kept")
    return p, notes, measured


def _nmea_seconds(hhmmss):
    """NMEA HHMMSS.sss as seconds of day, NaN where it is not a time."""
    v = np.asarray(hhmmss, float)
    h = np.floor(v / 10000.0)
    m = np.floor((v - h * 10000.0) / 100.0)
    s = v - h * 10000.0 - m * 100.0
    out = h * 3600.0 + m * 60.0 + s
    return np.where((v > 0) & (h < 24) & (m < 60) & (s < 60), out, np.nan)


def invert_turntable(M_g=None, T_a=None):
    """Turntable matrices (SI -> counts) to the wire convention (counts -> SI).

    Kept as a named function with this docstring because the direction is the
    single easiest thing to get wrong in the whole chain, and getting it wrong
    produces a result that is plausible, stable, and off by the square of the
    scale factor.
    """
    out = {}
    if M_g is not None:
        out["MG"] = list(np.linalg.inv(np.asarray(M_g, float)).ravel())
    if T_a is not None:
        out["TA"] = list(np.linalg.inv(np.asarray(T_a, float)).ravel())
    return out


class CalWorker(QtCore.QThread):
    """Serial conversation with the car's CAL command set.

    Its own worker rather than SdBrowser's: that one only understands !OK, !ERR
    and directory listings, and teaching it a second protocol would couple two
    unrelated things together.
    """

    line = QtCore.Signal(str)
    result = QtCore.Signal(str, bool, str)     # command, ok, message
    status = QtCore.Signal(str)

    def __init__(self, port, baud=115200, parent=None):
        super().__init__(parent)
        self._port = port
        self._baud = baud
        self._queue = []
        self._lock = QtCore.QMutex()
        self._running = True

    @staticmethod
    def _drain(ser):
        """Whatever has already arrived, without waiting for more.

        `ser.read(4096)` blocks until 4096 bytes or the port timeout, and with
        telemetry streaming continuously that is ~0.36 s of latency on every
        reply - measured as 1 s a line over a 153-line track upload. Reading
        `in_waiting` returns at once; the caller's own msleep paces the loop.
        """
        n = ser.in_waiting
        return ser.read(n) if n else b""

    def submit(self, command):
        with QtCore.QMutexLocker(self._lock):
            self._queue.append(command)

    def stop(self):
        self._running = False
        self.wait(3000)

    def run(self):
        try:
            ser = serialport.open_port(self._port, self._baud,
                                       timeout=1.0)
        except serial.SerialException as exc:
            self.status.emit("Could not open %s: %s" % (self._port, exc))
            return
        self.status.emit("Connected to %s" % self._port)
        self._reader = LineReader()
        # Let framing lock before anything is sent. Cheap insurance: a command
        # issued into an unsynchronised stream gets an answer that is there but
        # unreadable, which is the most misleading failure of the lot.
        t0 = QtCore.QDateTime.currentMSecsSinceEpoch()
        while (not self._reader.synced
               and QtCore.QDateTime.currentMSecsSinceEpoch() - t0 < 1500):
            self._reader.feed(self._drain(ser))
            self.msleep(20)
        if not self._reader.synced:
            # No frames at all is normal when telemetry is paused; text replies
            # still parse, there is simply nothing to synchronise against.
            self.status.emit("no telemetry frames seen - proceeding anyway")
        try:
            while self._running:
                with QtCore.QMutexLocker(self._lock):
                    cmd = self._queue.pop(0) if self._queue else None
                if cmd is None:
                    # Keep reading while idle rather than flushing. The reader
                    # has to stay synchronised with the frame stream, and a
                    # flush is precisely what breaks that.
                    self._reader.feed(self._drain(ser))
                    self.msleep(40)
                    continue
                self._one(ser, cmd)
        except serial.SerialException as exc:
            self.status.emit("Serial error: %s" % exc)
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self.status.emit("Disconnected")

    def _one(self, ser, cmd, timeout=8.0):
        # No flush before writing: see LineReader.
        ser.write((cmd + "\n").encode())
        ser.flush()
        t0 = QtCore.QDateTime.currentMSecsSinceEpoch()
        while QtCore.QDateTime.currentMSecsSinceEpoch() - t0 < timeout * 1000:
            lines = self._reader.feed(self._drain(ser))
            if not lines:
                self.msleep(5)
                continue
            for raw in lines:
                if raw.startswith("$"):
                    continue                   # a telemetry CSV line, if any
                if raw.startswith("CAL "):
                    self.line.emit(raw)        # part of a CAL? dump
                elif raw.startswith("!ENDCAL"):
                    self.result.emit(cmd, True, "read back")
                    return
                elif raw.startswith("!TRACKDEF,"):
                    # One venue of the table; the listing ends with !ENDTRACKS.
                    self.line.emit(raw)
                elif raw.startswith("!ENDTRACKS"):
                    self.result.emit(cmd, True, raw)
                    return
                elif (raw.startswith("!CAL,") or raw.startswith("!REF,")
                      or raw.startswith("!SEC,") or raw.startswith("!TRK,")
                      or raw.startswith("!TRACKS,") or raw.startswith("!BEST,")
                      or raw.startswith("!RING,done")):
                    self.result.emit(cmd, True, raw)
                    return
                elif raw.startswith("!ERR"):
                    self.result.emit(cmd, False, raw.split(",", 1)[-1])
                    return
        self.result.emit(cmd, False, "timed out - no reply from the car")


class EstimatorSetup(QtWidgets.QWidget):
    """The tab. Owns a log, a parameter set, a comparison, and a serial link."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.live = None            # set by AnalysisWindow, for the port veto
        self.browser = None
        self.worker = None
        self.params = defaults()
        self.notes = {}
        self.sources = {}           # key -> "default" | "measured" | "override"
        # The car's venue table, {slot: name}, from "!TRACKDEF" lines. Read on
        # connect because the Lap Analysis tab tags an uploaded reference with
        # one of these ids, and a slot is a position in the card's /TRACKS
        # listing - so any list assembled on the PC is a guess and this is
        # not.
        self.car_tracks = {}
        self.car_best = ""          # the car's "!BEST" reply, as it came
        self.log = None             # dict of channels from the loaded CSV
        self.t = None
        self.path = None

        root = QtWidgets.QVBoxLayout(self)

        bar = QtWidgets.QHBoxLayout()
        open_btn = QtWidgets.QPushButton("Load log...")
        open_btn.clicked.connect(self.open_log)
        self.run_btn = QtWidgets.QPushButton("Run estimation")
        self.run_btn.clicked.connect(self.run_estimation)
        self.run_btn.setEnabled(False)
        self.log_label = QtWidgets.QLabel("no log loaded")
        bar.addWidget(open_btn)
        bar.addWidget(self.run_btn)
        bar.addWidget(self.log_label, 1)
        root.addLayout(bar)

        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)

        # ---- left: the parameters
        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.addWidget(QtWidgets.QLabel(
            "<b>Firmware parameters</b> &mdash; edit any value to override"))
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["key", "values", "source", "note"])
        self.table.horizontalHeader().setSectionResizeMode(
            1, QtWidgets.QHeaderView.Stretch)
        self.table.itemChanged.connect(self._on_edit)
        lv.addWidget(self.table, 1)

        bb = QtWidgets.QHBoxLayout()
        for text, fn in (("Reset to defaults", self.reset_defaults),
                         ("Paste turntable M_g / T_a...", self.paste_turntable),
                         ("Save to file...", self.save_file),
                         ("Load from file...", self.load_file)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            bb.addWidget(b)
        lv.addLayout(bb)
        split.addWidget(left)

        # ---- right: comparison and serial
        right = QtWidgets.QWidget()
        rv = QtWidgets.QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)
        rv.addWidget(QtWidgets.QLabel(
            "<b>24-state (PC) against 6-state (car)</b>, on the loaded log"))
        self.cmp_table = QtWidgets.QTableWidget(0, 4)
        self.cmp_table.setHorizontalHeaderLabels(
            ["metric", "24-state PC", "6-state car", "raw GPS"])
        self.cmp_table.horizontalHeader().setSectionResizeMode(
            QtWidgets.QHeaderView.Stretch)
        self.cmp_table.setMaximumHeight(220)
        rv.addWidget(self.cmp_table)

        self.plot = pg.PlotWidget()
        un.plain_axes(self.plot.getPlotItem())
        self.plot.setLabel("bottom", "session time", units="s")
        self.plot.setLabel("left", "position error vs GPS", units="m")
        self.plot.addLegend()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        rv.addWidget(self.plot, 1)

        box = QtWidgets.QGroupBox("Upload to car")
        gl = QtWidgets.QGridLayout(box)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(220)
        refresh = QtWidgets.QPushButton("Refresh")
        refresh.clicked.connect(self.refresh_ports)
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.conn_label = QtWidgets.QLabel("not connected")
        gl.addWidget(QtWidgets.QLabel("Port"), 0, 0)
        gl.addWidget(self.port_combo, 0, 1)
        gl.addWidget(refresh, 0, 2)
        gl.addWidget(self.connect_btn, 0, 3)
        gl.addWidget(self.conn_label, 1, 0, 1, 4)

        self.upload_btn = QtWidgets.QPushButton("Upload parameters")
        self.upload_btn.clicked.connect(self.upload)
        self.save_car_btn = QtWidgets.QPushButton("Save on car (CAL.TXT)")
        self.save_car_btn.clicked.connect(lambda: self._send("CAL SAVE"))
        self.read_btn = QtWidgets.QPushButton("Read back from car")
        self.read_btn.clicked.connect(self.read_back)
        gl.addWidget(self.upload_btn, 2, 0, 1, 2)
        gl.addWidget(self.save_car_btn, 2, 2)
        gl.addWidget(self.read_btn, 2, 3)
        rv.addWidget(box)

        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(400)
        self.console.setMaximumHeight(150)
        f = QtGui.QFont("Consolas")
        f.setStyleHint(QtGui.QFont.Monospace)
        self.console.setFont(f)
        rv.addWidget(self.console)
        split.addWidget(right)
        split.setSizes([620, 880])
        root.addWidget(split, 1)

        self.refresh_ports()
        self._fill_table()
        self._sync_conn()

    # ------------------------------------------------------------- the table
    def _fill_table(self):
        self.table.blockSignals(True)
        self.table.setRowCount(len(GROUPS))
        for row, (key, n, desc) in enumerate(GROUPS):
            vals = self.params.get(key, [0.0] * n)
            src = self.sources.get(key, "default")
            cells = [key, self._fmt(vals), src, self.notes.get(key, desc)]
            for col, text in enumerate(cells):
                it = QtWidgets.QTableWidgetItem(text)
                if col != 1:
                    it.setFlags(it.flags() & ~QtCore.Qt.ItemIsEditable)
                if col == 2:
                    it.setForeground(pg.mkColor(
                        {"override": "#F58518", "measured": "#54A24B"}
                        .get(src, "#888888")))
                self.table.setItem(row, col, it)
        self.table.resizeColumnsToContents()
        self.table.horizontalHeader().setSectionResizeMode(
            1, QtWidgets.QHeaderView.Stretch)
        self.table.blockSignals(False)

    @staticmethod
    def _fmt(vals):
        # Enough digits that a round trip through the table is lossless at
        # float32, which is what the firmware stores.
        return " ".join("%.9g" % v for v in vals)

    def _on_edit(self, item):
        if item.column() != 1:
            return
        key = self.table.item(item.row(), 0).text()
        want = GROUP_N[key]
        try:
            vals = [float(x) for x in item.text().replace(",", " ").split()]
        except ValueError:
            self._log("%s: not a list of numbers - reverted" % key)
            self._fill_table()
            return
        if len(vals) != want:
            self._log("%s needs %d values, got %d - reverted"
                      % (key, want, len(vals)))
            self._fill_table()
            return
        self.params[key] = vals
        self.sources[key] = "override"
        self.notes[key] = "edited by hand"
        self._fill_table()

    def reset_defaults(self):
        self.params = defaults()
        self.sources = {}
        self.notes = {}
        self._fill_table()
        self._log("parameters reset to the firmware's compiled defaults")

    def paste_turntable(self):
        """Take M_g and T_a from a turntable fit, in ITS convention, and invert.

        `turntable.calibrate_all()` returns matrices that map SI -> counts. The
        firmware wants counts -> SI. Doing that conversion here, behind a
        labelled button, is the whole point - it is the one step in the chain
        that silently produces a plausible wrong answer if it is skipped.
        """
        text, ok = QtWidgets.QInputDialog.getMultiLineText(
            self, "Paste turntable matrices",
            "Paste M_g then T_a as 18 numbers (row major, SI -> counts, the\n"
            "convention turntable.py returns). They are inverted here.", "")
        if not ok or not text.strip():
            return
        try:
            v = [float(x) for x in text.replace(",", " ").split()]
        except ValueError:
            self._log("turntable paste: not a list of numbers")
            return
        if len(v) != 18:
            self._log("turntable paste: expected 18 numbers, got %d" % len(v))
            return
        try:
            conv = invert_turntable(np.array(v[:9]).reshape(3, 3),
                                    np.array(v[9:]).reshape(3, 3))
        except np.linalg.LinAlgError:
            self._log("turntable paste: a matrix is singular, cannot invert")
            return
        for k, vals in conv.items():
            self.params[k] = vals
            self.sources[k] = "override"
            self.notes[k] = "turntable fit, inverted to counts -> SI"
        self._fill_table()
        self._log("turntable M_g and T_a inverted and loaded")

    def save_file(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save parameters", "cal.txt", "CAL text (*.txt);;All files (*)")
        if not path:
            return
        with open(path, "w") as fh:
            fh.write("# tsl_daq fusion calibration, counts -> SI, row major\n")
            for line in self.cal_lines(checksum=False):
                fh.write(line + "\n")
        self._log("wrote %s" % path)

    def load_file(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Load parameters", "", "CAL text (*.txt);;All files (*)")
        if not path:
            return
        n = 0
        with open(path) as fh:
            for raw in fh:
                raw = raw.strip()
                if raw.startswith("#") or not raw:
                    continue
                if raw.upper().startswith("CAL "):
                    raw = raw[4:]
                parts = raw.replace("*", " ").split()
                if not parts:
                    continue
                key = parts[0].upper()
                if key not in GROUP_N:
                    continue
                try:
                    vals = [float(x) for x in parts[1:1 + GROUP_N[key]]]
                except ValueError:
                    continue
                if len(vals) == GROUP_N[key]:
                    self.params[key] = vals
                    self.sources[key] = "override"
                    self.notes[key] = "loaded from %s" % os.path.basename(path)
                    n += 1
        self._fill_table()
        self._log("loaded %d groups from %s" % (n, path))

    # ------------------------------------------------------------- the log
    def open_log(self):
        start = os.path.join(paths.bundle_dir(), "sample_logs")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open telemetry log", start if os.path.isdir(start) else "",
            "Telemetry CSV (*.csv *.CSV);;All files (*)")
        if not path:
            return
        rows = load_log(self, path)
        if rows is None:
            self._log("cancelled - %s not loaded" % os.path.basename(path))
            return
        if not rows:
            QtWidgets.QMessageBox.warning(
                self, "Nothing to read",
                "No valid '$' telemetry records in that file.")
            return
        self.path = path
        self.t = np.array([r.get("uptime", np.nan) for r in rows], float)
        self.log = {}
        for name, kind in FIELDS:
            if kind == "text":
                continue
            col = np.array([r.get(name, np.nan) for r in rows], float)
            if np.isfinite(col).any():
                self.log[name] = col
        need = ("accelX", "gyroX", "latitude", "longitude", "speedMph", "heading")
        missing = [k for k in need if k not in self.log]
        self.run_btn.setEnabled(not missing)
        self.log_label.setText(
            "%s - %d records, %.0f s%s"
            % (os.path.basename(path), len(rows),
               self.t[-1] - self.t[0] if len(self.t) > 1 else 0,
               "   MISSING " + ", ".join(missing) if missing else ""))
        self._log("loaded %s (%d records)" % (os.path.basename(path), len(rows)))

    def run_estimation(self):
        if self.log is None:
            return
        self.run_btn.setEnabled(False)
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        QtWidgets.QApplication.processEvents()
        try:
            self._run_estimation()
        except Exception as exc:                 # noqa: BLE001
            self._log("estimation failed: %s" % exc)
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
            self.run_btn.setEnabled(True)

    def _run_estimation(self):
        d = self.log
        t = self.t
        A = np.c_[d["accelX"], d["accelY"], d["accelZ"]]
        G = np.c_[d["gyroX"], d["gyroY"], d["gyroZ"]]
        lat, lon = d["latitude"], d["longitude"]
        spd, hdg = d["speedMph"], d["heading"]
        valid = (np.isfinite(lat) & np.isfinite(lon) & (lat != 0) & (lon != 0)
                 & np.isfinite(spd) & (spd >= 0) & (spd < 200.0)
                 & np.isfinite(hdg) & (hdg >= 0) & (hdg < 360.0))
        # The no-fix sentinel is finite, non-zero and in range - it is a
        # perfectly well-formed 24N 121E, and TLM019 carries 1200 of them. The
        # tests above cannot see it; only distance from the rest of the session
        # can. Without this the sentinels stayed in the POPULATION even once the
        # frame was fixed: they sat in both error arrays 1000+ km out (1.1% of
        # the log, so they hid under p95 and showed only in the max), they were
        # handed to the 6-state as real fixes and made up part of the "updates
        # gated" figure, and params_from_log measured its position sigma from
        # scatter that included them. derive_channels has always applied this
        # to its own input, which is precisely why the asymmetry was invisible.
        valid &= ff.plausible_fix(lat, lon, valid)
        for j in range(3):
            valid &= ~flt.hampel_mask(A[:, j], window=11, sigmas=4.0)
            valid &= ~flt.hampel_mask(G[:, j], window=11, sigmas=4.0)
        if valid.sum() < 500:
            self._log("only %d usable samples - not enough to calibrate"
                      % int(valid.sum()))
            return

        p, notes, measured = params_from_log(t, A, G, lat, lon, spd, hdg,
                                             valid, d.get("imuSampleUtc"),
                                             d.get("gpsTime"))
        # An override the user has already made is THEIRS. Re-running the
        # estimation must not quietly throw away a tape-measured lever arm.
        kept = []
        for key in p:
            if self.sources.get(key) == "override":
                kept.append(key)
                continue
            self.params[key] = p[key]
            self.sources[key] = "measured" if key in measured else "default"
            self.notes[key] = notes.get(key, "")
        self._fill_table()
        if kept:
            self._log("kept your overrides for: %s" % ", ".join(sorted(kept)))

        self._compare(t, A, G, lat, lon, spd, hdg, valid)

    # --------------------------------------------------------- the comparison
    def _compare(self, t, A, G, lat, lon, spd, hdg, valid):
        """Run both filters over the log and tabulate what each is worth.

        Both are scored against the GPS they were given, which is a FLOOR and
        not truth: a filter that merely echoed its input would score zero here.
        It is still the comparison that matters, because the question this tab
        answers is "does the car's cheap filter track the PC's expensive one".
        """
        # ONE origin, chosen here and forced on the filter, after dropping
        # the implausible fixes. This used to be two: `valid` admits a spliced
        # 24.00000N 121.00000E no-fix sentinel (1200 of them in TLM019, 1128
        # surviving the Hampel masks; it passes "finite and non-zero" because
        # it IS finite and non-zero), choose_origin takes a MEDIAN, and
        # derive_channels runs plausible_fix() on its own input first - so the
        # reference frame sat 5.92 m north of the one the 24-state solved in.
        # That is a constant pedestal on the error of one filter and not the
        # other, flat across every speed bin, and it is not an estimator
        # property at all. _lap_rows converts fused position back through this
        # same origin, so it was in the lap times too.
        olat, olon = ff.choose_origin(lat, lon,
                                      ff.plausible_fix(lat, lon, valid))
        e, n = ff.ll_to_enu(lat, lon, olat, olon)

        self._log("running the 24-state estimator...")
        QtWidgets.QApplication.processEvents()
        lag = float(self.params["LAG"][0])
        kw = dict(origin=(olat, olon), gps_lag=lag,
                  lever_arm=self.params["R"] if any(self.params["R"]) else None)
        try:
            # boot="auto", for the same reason Lap Analysis uses it - and here
            # it is not an accuracy nicety, it is what keeps the filter from
            # free-running through the pit stops. GPS updates are gated on
            # `newfix`, and the fix stops changing precisely when the car does:
            # on TLM019 a new fix reached the filter on 0.30% of parked samples
            # against 49.65% while moving, with gaps up to 135.6 s. With no
            # zero-velocity update either (zupt follows boot) the 24-state
            # dead-reckoned for minutes, and 1 degree of tilt leaking gravity
            # into horizontal accel is 308 m after 60 s and 7.7 km after 300 s.
            # Measured 7656 m median over one such stretch. The 25 m reject
            # radius cannot rescue it: GATE_LOCKOUT counts REJECTED fixes and
            # none were arriving. Parked error 5488 m -> 0.32 m with this on.
            out, ekf24, cal, warn = ff.derive_channels(
                t, A, G, lat, lon, spd, hdg, valid, boot="auto", **kw)
        except ValueError as exc:
            # No stationary window in this log. A property of the log, not an
            # error - fall back and say so, rather than report kilometres of
            # "estimator error" that are really an un-anchored INS.
            out, ekf24, cal, warn = ff.derive_channels(
                t, A, G, lat, lon, spd, hdg, valid, **kw)
            warn = list(warn) + [
                "no boot calibration (%s) - fell back to the in-flight "
                "attitude guess, so expect large position error wherever the "
                "car was parked" % exc]
        for w in warn:
            self._log("warning: %s" % w)

        self._log("running the 6-state car filter with the parameters above...")
        QtWidgets.QApplication.processEvents()
        n6, e6, v6, gated6 = self._run_six(t, A, G, lat, lon, spd, hdg, valid,
                                           olat, olon)

        m24 = valid & np.isfinite(out["fused_posE"])
        err24 = np.hypot(out["fused_posE"][m24] - e[m24],
                         out["fused_posN"][m24] - n[m24])
        m6 = valid & np.isfinite(n6)
        err6 = np.hypot(e6[m6] - e[m6], n6[m6] - n[m6])
        v = spd * fz.MPH_TO_MS

        def split(dE, dN, course):
            """(along, cross) relative to the direction of travel.

            Worth the four lines: now that both filters compensate the GPS
            lag, both sit v*lag AHEAD of the fix, and a magnitude alone reads
            that as error when it is the one part of the residual that is
            deliberate. Along-track is the lag lead; cross-track is the number
            that says whether a filter is on the road.
            """
            c = np.cos(np.radians(course))
            s = np.sin(np.radians(course))
            return dE * s + dN * c, dE * c - dN * s

        al24, cr24 = split(out["fused_posE"][m24] - e[m24],
                           out["fused_posN"][m24] - n[m24], hdg[m24])
        al6, cr6 = split(e6[m6] - e[m6], n6[m6] - n[m6], hdg[m6])
        dv24 = out["fused_speed"][m24] - v[m24]
        dv6 = v6[m6] - v[m6]

        rows = [
            ("position vs GPS, median", "%.2f m" % np.median(err24),
             "%.2f m" % np.median(err6), "0 (reference)"),
            ("position vs GPS, p95", "%.2f m" % np.percentile(err24, 95),
             "%.2f m" % np.percentile(err6, 95), "-"),
            # Both filters now lead the fix by v*lag on purpose, so the
            # magnitude above is mostly that. These rows separate it from the
            # error that matters.
            ("  along-track median (lag lead)", "%+.2f m" % np.median(al24),
             "%+.2f m" % np.median(al6), "v x %.3f s" % lag),
            ("  cross-track median", "%+.2f m" % np.median(cr24),
             "%+.2f m" % np.median(cr6), "0 (reference)"),
            ("  cross-track p95 |err|",
             "%.2f m" % np.percentile(np.abs(cr24), 95),
             "%.2f m" % np.percentile(np.abs(cr6), 95), "-"),
            # mph, like every other speed the GUI shows. The comparison is
            # between two estimators, so the unit only has to be consistent -
            # but "consistent with everything else" is the point of units.py.
            ("speed vs GPS, median", "%+.3f mph" % (np.median(dv24) * un.MPH_PER_MS),
             "%+.3f mph" % (np.median(dv6) * un.MPH_PER_MS), "0 (reference)"),
            ("speed vs GPS, p95 |err|",
             "%.3f mph" % (np.percentile(np.abs(dv24), 95) * un.MPH_PER_MS),
             "%.3f mph" % (np.percentile(np.abs(dv6), 95) * un.MPH_PER_MS), "-"),
            ("updates gated", "%.1f%%" % (100.0 * ekf24.n_gated
                                          / max(ekf24.n_updates + ekf24.n_gated, 1)),
             "%.1f%%" % gated6, "-"),
            ("states", "24", "6", "-"),
        ]

        # Lap times, when a track covers this log - the number that actually
        # matters to a driver, and the one place the two filters can disagree
        # in a way the position error does not reveal.
        try:
            rows += self._lap_rows(t, lat, lon, valid, out, olat, olon,
                                   n6, e6, spd)
        except Exception as exc:                 # noqa: BLE001
            self._log("lap comparison skipped: %s" % exc)

        self.cmp_table.setRowCount(len(rows))
        for r, cells in enumerate(rows):
            for c, text in enumerate(cells):
                it = QtWidgets.QTableWidgetItem(text)
                it.setFlags(it.flags() & ~QtCore.Qt.ItemIsEditable)
                self.cmp_table.setItem(r, c, it)

        self.plot.clear()
        self.plot.plot(t[m24], err24, pen=pg.mkPen(PALETTE[0], width=1),
                       name="24-state (PC)", antialias=False)
        self.plot.plot(t[m6], err6, pen=pg.mkPen(PALETTE[1], width=1),
                       name="6-state (car)", antialias=False)
        self._log("comparison done: 24-state %.2f m, 6-state %.2f m (median)"
                  % (np.median(err24), np.median(err6)))

    def _run_six(self, t, A, G, lat, lon, spd, hdg, valid, olat, olon):
        """The car's filter, driven with exactly the parameters in the table."""
        Mg = np.array(self.params["MG"], float).reshape(3, 3)
        Ta = np.array(self.params["TA"], float).reshape(3, 3)
        bg = np.array(self.params["BG"], float)
        ba = np.array(self.params["BA"], float)
        fwd = np.array(self.params["FWD"], float)
        lt_ = np.array(self.params["LAT"], float)
        up = np.array(self.params["UP"], float)
        r_imu = np.array(self.params["R"], float)
        lag = float(self.params["LAG"][0])
        sig_p, sig_v, sig_c = (float(x) for x in self.params["SIG"])

        cal = fz.Calibration()
        cal.up, cal.fwd, cal.lat = up, fwd, lt_
        cal.gyro_bias = bg
        cal.r_imu = r_imu
        cal.gps_lag = lag
        # fusion.Ekf6 carries a scalar scale; the matrix is applied here, before
        # the filter sees the samples, so the two agree exactly on the diagonal
        # case and the off-diagonal terms are not silently dropped.
        gyro_si = (G - bg) @ Mg.T               # rad/s, IMU axes
        accel_si = (A - ba) @ Ta.T              # m/s^2, IMU axes
        # Ekf6 expects counts and applies cal.gyro_k/ACCEL_LSB_PER_G itself, so
        # feed it back through the nominal scales it will undo.
        cal.gyro_k = -1.0 / fz.GYRO_LSB_PER_DPS
        g_counts = gyro_si / (fz.DEG / fz.GYRO_LSB_PER_DPS)
        a_counts = accel_si / (fz.G0 / fz.ACCEL_LSB_PER_G)
        cal.gyro_bias = np.zeros(3)             # already removed above
        cal.accel_k = 1.0

        N, E = fz.ll_to_ne(lat, lon, olat, olon)
        newfix = np.r_[True, (np.diff(lat) != 0) | (np.diff(lon) != 0)]
        # Where the car is demonstrably stopped, for the zero-speed update.
        # The SAME call boot_cal makes for the 24-state, on raw counts and the
        # same arguments, so the comparison is not decided by the two filters
        # holding different ideas of "stopped".
        still_z = bcal.stationary_mask(t, spd * fz.MPH_TO_MS, A)
        # The car trims the two HORIZONTAL channels with what it measures in
        # its boot still window, and leaves the vertical alone. Reproduce that
        # here rather than skip it: without the trim the comparison would flatter
        # the car filter at the start of a log and punish it in the middle,
        # depending on how fast its bias state caught up.
        still = valid & (spd < 1.0)
        if still.sum() > 50:
            k = np.where(still)[0][:200]
            amean = accel_si[k].mean(axis=0)
            accel_si = accel_si - (float(amean @ fwd) * fwd
                                   + float(amean @ lt_) * lt_)
            a_counts = accel_si / (fz.G0 / fz.ACCEL_LSB_PER_G)

        ekf = fz.Ekf6(cal)
        last = None
        started = False
        nn = np.full(len(t), np.nan)
        ee = np.full(len(t), np.nan)
        vv = np.full(len(t), np.nan)
        for i in range(len(t)):
            if not started:
                if valid[i] and spd[i] > 8.0:
                    ekf.init_from_gps(N[i], E[i], spd[i] * fz.MPH_TO_MS, hdg[i])
                    last = t[i]
                    started = True
                continue
            ekf.predict(float(t[i] - last), g_counts[i - 1], a_counts[i - 1])
            last = t[i]
            # Before the GPS block, because this is the sample's only update
            # whenever the car is parked - `newfix` is false there by
            # construction, the fix stopping the moment the car does.
            if still_z[i]:
                ekf.update_zero_speed()
            if valid[i] and newfix[i]:
                ekf.update_position(N[i], E[i], sigma=sig_p)
                ekf.update_speed(spd[i] * fz.MPH_TO_MS, sigma=sig_v)
                ekf.update_course(float(hdg[i]), sigma_deg=sig_c)
            nn[i], ee[i], vv[i] = ekf.x[fz.I_N], ekf.x[fz.I_E], ekf.x[fz.I_V]
        gated = 100.0 * ekf.n_gated / max(ekf.n_updates + ekf.n_gated, 1)
        return nn, ee, vv, gated

    def _lap_rows(self, t, lat, lon, valid, out, olat, olon, n6, e6,
                  speed=None):
        """Lap times from each solution, when a track matches this log.

        The speed gate goes through so these counts match the Lap Analysis tab
        and the car: without it the first crossing of the session has to arm
        itself like any other and the whole table reads one lap short.
        """
        best = None
        for name in lt.Track.available():
            trk = lt.Track.load(name)
            px, py = trk.enu(lat[valid], lon[valid])
            s, lateral, ok = lt.project(trk, px, py)
            if ok.sum() < 100:
                continue
            med = float(np.nanmedian(np.abs(lateral[ok])))
            if med < 25.0 and (best is None or med < best[0]):
                best = (med, name, trk)
        if best is None:
            return [("laps", "no track matches this log", "-", "-")]
        _med, name, trk = best

        mph = None if speed is None else np.asarray(speed, float)

        def laps_of(tt, la_, lo_, sel):
            px, py = trk.enu(la_, lo_)
            s, lateral, ok = lt.project(trk, px, py)
            return lt.find_laps(tt[ok], s[ok], trk,
                                speed_mph=None if mph is None
                                else mph[sel][ok], lateral=lateral[ok])

        raw = laps_of(t[valid], lat[valid], lon[valid], valid)
        phi = math.radians(olat)
        m_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
        m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
        m24 = valid & np.isfinite(out["fused_posE"])
        l24 = laps_of(t[m24], olat + out["fused_posN"][m24] / m_lat,
                      olon + out["fused_posE"][m24] / m_lon, m24)
        m6 = valid & np.isfinite(n6)
        l6 = laps_of(t[m6], olat + n6[m6] / m_lat, olon + e6[m6] / m_lon, m6)

        def fmt(ls):
            return ("%d laps, best %s" % (len(ls), lt.format_time(
                min(x["lap_time"] for x in ls)))) if ls else "none found"

        rows = [("track", name, "", ""),
                ("laps", fmt(l24), fmt(l6), fmt(raw))]
        if raw and (l24 or l6):
            # Each column against raw over ITS OWN overlap. This used to be one
            # shared k = min(raw, l24, l6), which made each filter's score
            # depend on how well the other one did: on TLM019 the 24-state
            # found 9 laps of 11, that truncated the 6-state to the same 9, and
            # the 6-state read 3.663 s. Fixing the 24-state to 11 laps moved
            # the 6-state to 14.249 s with nothing about it changed, because
            # laps 10 and 11 were finally in the comparison. A number that
            # moves when a different solution improves cannot be read at all.
            def worst(ls):
                if not ls:
                    return "no laps found", 0
                k = min(len(raw), len(ls))
                d = max(abs(ls[i]["lap_time"] - raw[i]["lap_time"])
                        for i in range(k))
                return "%.3f s" % d, k

            w24, k24 = worst(l24)
            w6, k6 = worst(l6)
            rows.append(("worst lap-time difference from raw GPS", w24, w6,
                         "0 (reference)"))
            # Said out loud, because two columns measured over different
            # numbers of laps are not comparable and the table must not imply
            # that they are.
            rows.append(("  laps compared", "%d of %d" % (k24, len(raw)),
                         "%d of %d" % (k6, len(raw)), "%d" % len(raw)))
        return rows

    # ------------------------------------------------------------ the serial
    def refresh_ports(self):
        cur = self.port_combo.currentData()
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem("%s  %s" % (p.device, p.description or ""),
                                    p.device)
        if cur:
            i = self.port_combo.findData(cur)
            if i >= 0:
                self.port_combo.setCurrentIndex(i)

    def _port(self):
        return self.port_combo.currentData() or ""

    def port_busy(self):
        """Veto reason for the other tabs, or None."""
        if self.worker and self.worker.isRunning():
            return "the Estimator Setup tab is using the port"
        return None

    def _sync_conn(self):
        on = bool(self.worker and self.worker.isRunning())
        other = None
        if self.live is not None and self.live.is_connected():
            other = "live telemetry is using the port"
        elif self.browser is not None and self.browser.live_guard():
            other = self.browser.live_guard()
        self.connect_btn.setText("Disconnect" if on else "Connect")
        self.connect_btn.setEnabled(on or other is None)
        for b in (self.upload_btn, self.save_car_btn, self.read_btn):
            b.setEnabled(on)
        self.conn_label.setText(
            "connected on %s" % self._port() if on else (other or "not connected"))

    def toggle_connection(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop()
            self.worker = None
            self._sync_conn()
            return
        port = self._port()
        if not port:
            self._log("no serial port selected")
            return
        self.worker = CalWorker(port)
        self.worker.line.connect(self._on_line)
        self.worker.result.connect(self._on_result)
        self.worker.status.connect(self._log)
        self.worker.start()
        self._sync_conn()
        # Which venues this car knows. Asked once, here, rather than at the
        # moment of an upload: the answer decides which id a reference is
        # tagged with, and a tag is not something to guess at.
        self.car_tracks = {}
        self._send("TRACKS")

    def _send(self, cmd):
        if not (self.worker and self.worker.isRunning()):
            self._log("not connected")
            return False
        self._log("-> %s" % cmd)
        self.worker.submit(cmd)
        return True

    def send_lines(self, lines, label=""):
        """Queue arbitrary command lines on this tab's connection.

        Exposed so the Lap Analysis tab can upload a reference lap without
        opening a SECOND serial connection to the same radio. Three owners for
        one port is already enough; a fourth that could be connected at the
        same time as the others would be a race rather than a feature.
        """
        if not (self.worker and self.worker.isRunning()):
            return False
        if label:
            self._log("--- %s ---" % label)
        for ln in lines:
            self._send(ln)
        return True

    def cal_lines(self, checksum=True):
        """The exact lines the firmware parses, in the order it should get them.

        The checksum is the same CRC16 the telemetry carries. It is not
        decoration: a calibration corrupted in flight would be ACCEPTED, and
        every channel downstream would be quietly wrong with nothing to show for
        it. The car refuses a line whose checksum does not match.
        """
        out = []
        for key, n, _d in GROUPS:
            vals = self.params.get(key, [0.0] * n)
            body = "%s %s" % (key, " ".join("%.9g" % v for v in vals))
            if checksum:
                body += "*%04X" % crc16(body.encode("ascii"))
            out.append("CAL " + body)
        return out

    def upload(self):
        if not (self.worker and self.worker.isRunning()):
            self._log("not connected")
            return
        if np.allclose(self.params["R"], 0.0):
            if QtWidgets.QMessageBox.question(
                    self, "Lever arm is zero",
                    "The lever arm is still (0, 0, 0).\n\n"
                    "Driving cannot measure it, so it will stay zero until you "
                    "enter a tape measurement. That is a valid choice - it only "
                    "affects the published body accelerations - but it is worth "
                    "being deliberate about.\n\nUpload anyway?"
            ) != QtWidgets.QMessageBox.Yes:
                return
        for line in self.cal_lines():
            self._send(line)
        self._log("uploaded %d groups; use Save on car to keep them across a "
                  "power cycle" % len(GROUPS))

    def read_back(self):
        self._pending_read = []
        self._send("CAL?")

    def _on_line(self, raw):
        self._log("<- %s" % raw)
        if raw.startswith("!TRACKDEF,"):
            f = raw.split(",")
            if len(f) >= 3:
                try:
                    self.car_tracks[int(f[1])] = f[2]
                except ValueError:
                    pass
            return
        if not hasattr(self, "_pending_read"):
            return
        self._pending_read.append(raw)

    def _on_result(self, cmd, ok, msg):
        self._log("<- %s" % msg if ok else "<- FAILED: %s" % msg)
        if cmd == "TRACKS" and ok:
            self._log("   the car knows %d venues: %s"
                      % (len(self.car_tracks),
                         ", ".join("%d=%s" % (i, self.car_tracks[i])
                                   for i in sorted(self.car_tracks))))
        if msg.startswith("!BEST,"):
            # The car reporting its ONE reference lap - time, lock state, and
            # (newer firmware) the venue it is tagged with and its length.
            self.car_best = msg
        if cmd == "CAL?" and ok and getattr(self, "_pending_read", None):
            self._apply_read_back(self._pending_read)
            self._pending_read = []

    def _apply_read_back(self, lines):
        """Compare what the car reports against what is in the table."""
        got = {}
        for raw in lines:
            parts = raw.split()
            if len(parts) < 2 or parts[0].upper() != "CAL":
                continue
            key = parts[1].upper()
            if key not in GROUP_N:
                continue
            try:
                got[key] = [float(x) for x in parts[2:2 + GROUP_N[key]]]
            except ValueError:
                continue
        if not got:
            self._log("read back: nothing parsed")
            return
        bad = []
        for key, vals in got.items():
            mine = self.params.get(key)
            if mine is None or len(mine) != len(vals):
                continue
            # float32 on the car, and the text carries 9 significant digits, so
            # anything past a part in 1e-6 is a real difference, not rounding.
            if not np.allclose(vals, mine, rtol=1e-6, atol=1e-9):
                bad.append(key)
        # BG is the one group the car is ENTITLED to change: its boot still
        # window re-measures gyro bias, which moves with temperature between
        # the bench and the grid, and the fresh number is the better one.
        # Reporting that as a mismatch would train you to ignore real ones.
        if "BG" in bad:
            bad.remove("BG")
            self._log("BG differs - expected: the car re-measured it at boot, "
                      "%s" % " ".join("%.2f" % v for v in got["BG"]))
        if bad:
            self._log("read back DIFFERS from the table for: %s" % ", ".join(bad))
        else:
            self._log("read back matches the table for every other group")

    def _log(self, text):
        self.console.appendPlainText(text)

    def closeEvent(self, event):
        if self.worker and self.worker.isRunning():
            self.worker.stop()
        super().closeEvent(event)
