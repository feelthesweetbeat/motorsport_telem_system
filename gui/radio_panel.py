# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""The Radios panel on the Device tab: read, scan and configure both XBees.

It owns no serial port. Every operation is handed to the file-access worker
(analysis.SdWorker) as a ("CALL", kind, fn) job, so it shares that connection
and inherits its exclusion with the Live tab. The radio protocol itself is in
xbee_config.py; this file is only the form.

Three actions:
  Read     - both radios' settings and link counters. The car is read over the
             air, so nothing comes out of its socket.
  Scan     - energy on each of the 64 channels at both ends, with the car's
             stream muted for the scan (firmware QUIET), then a proposed
             channel mask that leaves out the noisiest channels.
  Write    - only what changed, car first. Settings both radios must agree on
             (rate, network id, preamble, channel mask, addressing) are one
             control each, so they cannot be set to disagree from here.

Serial baud (BD) is shown but not editable: the car's must equal the
firmware's TLM_BAUD and the pit's the GUI's, and changing either from here
would cut the link being used to change it.
"""
import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets

import units as un
import xbee_config as xc

SIDES = ("pit", "car")
BD_TEXT = {0: "1200", 1: "2400", 2: "4800", 3: "9600", 4: "19200",
           5: "38400", 6: "57600", 7: "115200", 8: "230400", 9: "460800",
           10: "921600"}
NOISE_FLOOR_DBM = -120          # bottom of the bars
PIT_COLOUR, CAR_COLOUR, OFF_COLOUR = "#4C78A8", "#F58518", "#808080"
WARN = "color:#c08030;"
DIM = "color:#909090;"


def _hex_edit(digits):
    e = QtWidgets.QLineEdit()
    e.setValidator(QtGui.QRegularExpressionValidator(
        QtCore.QRegularExpression("[0-9A-Fa-f]{1,%d}" % digits)))
    e.setMaxLength(digits)
    return e


class RadioPanel(QtWidgets.QWidget):
    def __init__(self, browser, parent=None):
        super().__init__(parent)
        self.browser = browser
        self.current = None         # last read_radios() result
        self.noise = None           # last scan_noise() result
        self._hooked = None         # the worker whose signal is connected
        self._busy = False

        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        outer.addWidget(scroll)
        body = QtWidgets.QWidget()
        scroll.setWidget(body)
        v = QtWidgets.QVBoxLayout(body)

        title = QtWidgets.QLabel("Radios (XBee LPX 900)")
        title.setStyleSheet("font-weight:bold;")
        v.addWidget(title)

        btns = QtWidgets.QHBoxLayout()
        self.read_btn = QtWidgets.QPushButton("Read radios")
        self.read_btn.setToolTip(
            "Read both radios. The car's is read over the air, so the car "
            "must be powered; telemetry keeps flowing meanwhile.")
        self.scan_btn = QtWidgets.QPushButton("Scan noise")
        self.scan_btn.setToolTip(
            "Measure the energy on every channel at both ends. The car stops "
            "sending live telemetry for about 10 seconds so the scan hears "
            "the band, not the car. On-car logging continues.")
        self.write_btn = QtWidgets.QPushButton("Write changes")
        self.write_btn.setToolTip(
            "Save what you changed to both radios, car first. Only changed "
            "values are written.")
        self.read_btn.clicked.connect(self.read)
        self.scan_btn.clicked.connect(self.scan)
        self.write_btn.clicked.connect(self.write)
        for b in (self.read_btn, self.scan_btn, self.write_btn):
            btns.addWidget(b)
        btns.addStretch(1)
        v.addLayout(btns)

        self.status = QtWidgets.QLabel(
            "Press \"Connect: SD card + radios\" at the top, then Read radios.")
        self.status.setWordWrap(True)
        self.status.setStyleSheet(DIM)
        v.addWidget(self.status)

        v.addWidget(self._build_settings())
        v.addWidget(self._build_noise(), 1)
        self._sync_enabled()

    # ------------------------------------------------------------ layout ---
    def _build_settings(self):
        box = QtWidgets.QGroupBox("Settings")
        g = QtWidgets.QGridLayout(box)
        g.addWidget(QtWidgets.QLabel(""), 0, 0)
        for c, side in enumerate(SIDES, start=1):
            h = QtWidgets.QLabel(side.capitalize())
            h.setStyleSheet("font-weight:bold;")
            g.addWidget(h, 0, c)
        self.ro = {s: {} for s in SIDES}        # read-only labels
        self.ed = {s: {} for s in SIDES}        # per-side editors
        row = 1

        def ro_row(key, label, tip=""):
            nonlocal row
            lab = QtWidgets.QLabel(label)
            lab.setToolTip(tip)
            g.addWidget(lab, row, 0)
            for c, side in enumerate(SIDES, start=1):
                w = QtWidgets.QLabel("-")
                w.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
                self.ro[side][key] = w
                g.addWidget(w, row, c)
            row += 1

        def ed_row(key, label, make, tip=""):
            nonlocal row
            lab = QtWidgets.QLabel(label)
            lab.setToolTip(tip)
            g.addWidget(lab, row, 0)
            for c, side in enumerate(SIDES, start=1):
                w = make()
                w.setToolTip(tip)
                self.ed[side][key] = w
                g.addWidget(w, row, c)
            row += 1

        def pl_combo():
            cb = QtWidgets.QComboBox()
            for k, dbm in xc.PL_DBM.items():
                cb.addItem("%+d dBm" % dbm if dbm else "0 dBm", k)
            return cb

        def spin(hi):
            def make():
                s = QtWidgets.QSpinBox()
                s.setRange(0, hi)
                return s
            return make

        def name_edit():
            e = QtWidgets.QLineEdit()
            e.setMaxLength(xc.NI_MAX)
            return e

        ro_row("addr", "Address", "64-bit serial number (SH SL)")
        ed_row("NI", "Name", name_edit, "Node identifier, up to 20 characters")
        ro_row("fw", "Firmware / hardware", "VR / HV")
        ro_row("bd", "Serial baud",
               "BD. Display only: must match the firmware (car) and the GUI "
               "(pit).")
        ro_row("dest", "Sends to", "DH/DL")
        ed_row("PL", "TX power", pl_combo,
               "Conducted power, US/Canada. +19 dBm is the maximum.")
        ed_row("RR", "Unicast retries", spin(15),
               "RR: MAC retries for each unicast packet that is not "
               "acknowledged")
        ed_row("MT", "Broadcast repeats", spin(15),
               "MT: extra copies of each broadcast packet")
        ro_row("rssi", "Last packet RSSI",
               "DB: signal strength of the last packet this radio received")
        ro_row("vcc", "Supply", "%V")
        ro_row("temp", "Temperature", "TP")
        ro_row("gd", "Good packets", "GD, since power-up")
        ro_row("tr", "TX failures", "TR: transmissions that failed, since "
               "power-up")
        ro_row("ea", "MAC ACK failures", "EA: unicasts never acknowledged, "
               "since power-up")

        line = QtWidgets.QFrame()
        line.setFrameShape(QtWidgets.QFrame.HLine)
        g.addWidget(line, row, 0, 1, 3)
        row += 1
        both = QtWidgets.QLabel("Both radios")
        both.setStyleSheet("font-weight:bold;")
        g.addWidget(both, row, 0, 1, 3)
        row += 1

        self.sh = {}            # shared editors
        self.sh_note = {}       # per shared row: "pit X / car Y" if they differ

        def sh_row(key, label, w, tip=""):
            nonlocal row
            lab = QtWidgets.QLabel(label)
            lab.setToolTip(tip)
            w.setToolTip(tip)
            if isinstance(w, QtWidgets.QComboBox):
                # Long item texts must not push the car column off the panel.
                w.setSizeAdjustPolicy(
                    QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
                w.setMinimumContentsLength(14)
            note = QtWidgets.QLabel("")
            note.setStyleSheet(WARN)
            note.setWordWrap(True)
            self.sh[key], self.sh_note[key] = w, note
            g.addWidget(lab, row, 0)
            g.addWidget(w, row, 1)
            g.addWidget(note, row, 2)
            row += 1

        br = QtWidgets.QComboBox()
        for k, bps in xc.BR_BPS.items():
            br.addItem("%d bit/s%s" % (bps, " - too slow for 40 Hz telemetry"
                                       if k == 0 else ""), k)
        sh_row("BR", "RF data rate", br,
               "BR. 10000 bit/s gains range but cannot carry the live stream.")
        sh_row("ID", "Network ID", _hex_edit(4),
               "ID, hex 0-7FFF. Radios only talk to the same ID.")
        hp = QtWidgets.QSpinBox()
        hp.setRange(0, 7)
        sh_row("HP", "Preamble ID", hp, "HP, 0-7. A second way to separate "
               "networks.")
        addr = QtWidgets.QComboBox()
        addr.addItem("Unicast - each sends only to the other", "unicast")
        addr.addItem("Broadcast - anyone on the network hears", "broadcast")
        sh_row("addressing", "Addressing", addr,
               "Unicast packets are acknowledged and retried; broadcast are "
               "repeated blind (MT) and any listener hears them.")
        cm = _hex_edit(16)
        cm.textChanged.connect(self._cm_changed)
        sh_row("CM", "Channel mask", cm,
               "CM, hex. Bit n = channel n. At least MF (25 in the US) must "
               "be enabled; the radio hops on the first 25 enabled and "
               "ignores the rest.")
        self.cm_count = QtWidgets.QLabel("")
        self.cm_count.setStyleSheet(DIM)
        g.addWidget(self.cm_count, row, 1, 1, 2)
        row += 1
        g.setColumnStretch(1, 1)
        g.setColumnStretch(2, 1)
        return box

    def _build_noise(self):
        box = QtWidgets.QGroupBox("Channel noise")
        v = QtWidgets.QVBoxLayout(box)
        self.plot = pg.PlotWidget()
        un.plain_axes(self.plot.getPlotItem())
        self.plot.setLabel("bottom", "channel")
        self.plot.setLabel("left", "peak energy", units="dBm")
        self.plot.setXRange(-1, xc.CH_COUNT)
        self.plot.setYRange(NOISE_FLOOR_DBM, -40)
        self.plot.addLegend(offset=(10, 10))
        self.plot.setMinimumHeight(220)
        self.pit_bars = pg.BarGraphItem(x=[], height=[], width=0.4,
                                        brush=PIT_COLOUR, name="pit")
        self.car_bars = pg.BarGraphItem(x=[], height=[], width=0.4,
                                        brush=CAR_COLOUR, name="car")
        self.plot.addItem(self.pit_bars)
        self.plot.addItem(self.car_bars)
        self.off_marks = pg.ScatterPlotItem(size=8, symbol="x",
                                            pen=pg.mkPen(OFF_COLOUR),
                                            name="not hopped on")
        self.plot.addItem(self.off_marks)
        self.plot.scene().sigMouseMoved.connect(self._hover)
        v.addWidget(self.plot, 1)

        row = QtWidgets.QHBoxLayout()
        self.quiet_btn = QtWidgets.QPushButton("Use the quietest channels")
        self.quiet_btn.setToolTip(
            "Put a mask in the Channel mask box that enables exactly the 25 "
            "quietest channels, judged by the worse of the two ends. Nothing "
            "is written until Write changes.")
        self.quiet_btn.clicked.connect(self._use_quietest)
        self.default_btn = QtWidgets.QPushButton("Factory mask")
        self.default_btn.setToolTip(
            "All channels except 19 (910.0 MHz). The radio then hops on "
            "channels 0-18 and 20-25 only, the first 25 enabled.")
        self.default_btn.clicked.connect(
            lambda: self.sh["CM"].setText("%X" % xc.CM_DEFAULT))
        row.addWidget(self.quiet_btn)
        row.addWidget(self.default_btn)
        row.addStretch(1)
        v.addLayout(row)
        self.noise_note = QtWidgets.QLabel(
            "Scan noise to see what else is on the band at each end. "
            "Channel n is 902,400,000 + 400,000 n Hz.")
        self.noise_note.setWordWrap(True)
        self.noise_note.setStyleSheet(DIM)
        v.addWidget(self.noise_note)
        return box

    # ------------------------------------------------------- plumbing ---
    def _worker(self):
        w = self.browser.worker
        if not (w and w.isRunning()):
            QtWidgets.QMessageBox.information(
                self, "Not connected",
                "Press \"Connect: SD card + radios\" at the top first (Live "
                "Telemetry must be disconnected; the two share the port).")
            return None
        if w is not self._hooked:
            w.called.connect(self._on_called)
            self._hooked = w
        return w

    def _submit(self, kind, fn, text):
        w = self._worker()
        if w is None:
            return
        self._busy = True
        self._sync_enabled()
        self.status.setText(text)
        self.status.setStyleSheet(DIM)
        w.submit(("CALL", kind, fn))

    def _sync_enabled(self):
        have = self.current is not None
        self.read_btn.setEnabled(not self._busy)
        self.scan_btn.setEnabled(not self._busy)
        self.write_btn.setEnabled(not self._busy and have)
        self.quiet_btn.setEnabled(not self._busy and self.noise is not None)
        car_ok = have and self.current.get("car") is not None
        for key, w in self.ed["car"].items():
            w.setEnabled(car_ok)
        for key, w in self.sh.items():
            # Changing a shared setting on the pit alone would split the pair.
            w.setEnabled(car_ok)

    def _on_called(self, kind, result):
        self._busy = False
        if isinstance(result, Exception):
            self.status.setText("%s failed: %s" % (kind, result))
            self.status.setStyleSheet(WARN)
            self._sync_enabled()
            return
        if kind == "read":
            self.current = result
            self._show(result)
            car = result.get("car")
            self.status.setText(
                "Read both radios." if car else
                "Read the pit radio. The car did not answer - is it powered "
                "and on the same network ID, rate and channel mask?")
            self.status.setStyleSheet(DIM if car else WARN)
        elif kind in ("scan", "scan+read"):
            if kind == "scan+read":     # a (read, scan) pair
                self.current, self.noise = result
                self._show(self.current)        # draws the noise too
            else:
                self.noise = result
                self._show_noise()
            self.status.setText("Scan done.")
        elif kind == "write":
            self.status.setText("; ".join(result) + ". Reading back...")
            self._sync_enabled()
            self.read()
            return
        self._sync_enabled()

    # ---------------------------------------------------------- actions ---
    def read(self):
        self._submit("read", xc.read_radios, "Reading both radios...")

    def scan(self):
        addr = self.current.get("car_addr") if self.current else None
        if self.current is None:
            # Without a read the car's address is not known yet; read first,
            # in the same job, so one click does both.
            def job(ser):
                cur = xc.read_radios(ser)
                return cur, xc.scan_noise(ser, cur.get("car_addr"))
            self._submit("scan+read", job, "Reading, then scanning (about 30 "
                         "seconds; the car's live stream pauses)...")
            return
        self._submit("scan", lambda ser: xc.scan_noise(ser, addr),
                     "Scanning the whole band (about 20 seconds; the car's "
                     "live stream pauses, its logging does not)...")

    def wanted(self):
        out = {"pit": {}, "car": {}, "shared": {}}
        for side in SIDES:
            e = self.ed[side]
            out[side] = {"NI": e["NI"].text(), "PL": e["PL"].currentData(),
                         "RR": e["RR"].value(), "MT": e["MT"].value()}
        if self.current and self.current.get("car") is not None:
            out["shared"] = {
                "BR": self.sh["BR"].currentData(),
                "ID": int(self.sh["ID"].text() or "0", 16),
                "HP": self.sh["HP"].value(),
                "CM": int(self.sh["CM"].text() or "0", 16)}
            out["addressing"] = self.sh["addressing"].currentData()
        else:
            out["car"] = {}
        return out

    def write(self):
        if self.current is None:
            return
        wanted = self.wanted()
        try:
            todo = xc.plan(self.current, wanted)
        except xc.XBeeError as exc:
            QtWidgets.QMessageBox.warning(self, "Cannot write", str(exc))
            return
        if not todo["pit"] and not todo["car"]:
            self.status.setText("Nothing changed.")
            return
        lines = []
        for side in ("car", "pit"):
            if todo[side]:
                lines.append("%s: %s" % (side, ", ".join(c for c, _ in
                                                       todo[side])))
        msg = "Write these to the radios?\n\n" + "\n".join(lines)
        if wanted.get("shared", {}).get("BR") == 0:
            msg += ("\n\n10000 bit/s cannot carry the 40 Hz telemetry: the "
                    "live view will stop working until it is set back.")
        if any(c in ("ID", "HP", "BR", "CM") for c, _ in todo["car"]):
            msg += ("\n\nThe car is changed first. If the pit then fails, the "
                    "two will not hear each other until the pit is fixed to "
                    "match.")
        if QtWidgets.QMessageBox.question(
                self, "Write radio settings", msg,
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.Cancel) != QtWidgets.QMessageBox.Ok:
            return
        cur = self.current
        self._submit("write", lambda ser: xc.write_radios(ser, cur, wanted),
                     "Writing...")

    # ---------------------------------------------------------- display ---
    def _show(self, cur):
        pit, car = cur.get("pit"), cur.get("car")
        addr_of = {}
        for side, regs in (("pit", pit), ("car", car)):
            if regs and regs.get("SH") is not None:
                addr_of[(regs["SH"], regs["SL"])] = side
        for side, regs in (("pit", pit), ("car", car)):
            ro = self.ro[side]
            if regs is None:
                for w in ro.values():
                    w.setText("-")
                continue

            def g(k):
                return regs.get(k)
            ro["addr"].setText("%08X %08X" % (g("SH") or 0, g("SL") or 0))
            ro["fw"].setText("%X / %X" % (g("VR") or 0, g("HV") or 0))
            bd = g("BD")
            ro["bd"].setText(BD_TEXT.get(bd, "?") if bd is not None else "-")
            ro["bd"].setStyleSheet("" if bd == 7 else WARN)
            dest = (g("DH"), g("DL"))
            ro["dest"].setText(
                "everyone (broadcast)" if dest == xc.BROADCAST else
                "the %s" % addr_of[dest] if dest in addr_of else
                "%08X %08X" % (dest[0] or 0, dest[1] or 0))
            rssi = xc.rssi_dbm(g("DB"))
            ro["rssi"].setText("%d dBm" % rssi if rssi is not None
                               else "nothing received yet")
            mv = g("%V")
            ro["vcc"].setText("%.3f V" % (mv / 1000.0) if mv else "-")
            tp = g("TP")
            if tp is not None:
                tp = tp - 0x10000 if tp & 0x8000 else tp
            ro["temp"].setText("%d C" % tp if tp is not None else "-")
            for k, key in (("gd", "GD"), ("tr", "TR"), ("ea", "EA")):
                val = g(key)
                ro[k].setText("-" if val is None else str(val))
            e = self.ed[side]
            e["NI"].setText(g("NI") or "")
            i = e["PL"].findData(g("PL"))
            e["PL"].setCurrentIndex(max(0, i))
            e["RR"].setValue(g("RR") or 0)
            e["MT"].setValue(g("MT") or 0)

        # Shared rows show the pit's value, and flag a disagreement.
        def shared(key, fmt):
            a = pit.get(key) if pit else None
            b = car.get(key) if car else None
            note = ""
            if car is not None and a != b:
                note = "differ: pit %s, car %s" % (fmt(a), fmt(b))
            self.sh_note[key].setText(note)
            return a
        v = shared("BR", str)
        self.sh["BR"].setCurrentIndex(max(0, self.sh["BR"].findData(v)))
        v = shared("ID", lambda x: "%X" % x if x is not None else "-")
        self.sh["ID"].setText("%X" % v if v is not None else "")
        v = shared("HP", str)
        self.sh["HP"].setValue(v or 0)
        v = shared("CM", lambda x: "%X" % x if x is not None else "-")
        self.sh["CM"].setText("%X" % v if v is not None else "")
        uni = (pit and car and (pit.get("DH"), pit.get("DL")) ==
               (car.get("SH"), car.get("SL")) and
               (car.get("DH"), car.get("DL")) == (pit.get("SH"), pit.get("SL")))
        self.sh["addressing"].setCurrentIndex(0 if uni else 1)
        self.sh_note["addressing"].setText(
            "" if uni or car is None or
            ((pit.get("DH"), pit.get("DL")) == xc.BROADCAST and
             (car.get("DH"), car.get("DL")) == xc.BROADCAST)
            else "mixed: the two are not addressed to each other")
        self._show_noise()

    def _mask(self):
        try:
            return int(self.sh["CM"].text() or "0", 16)
        except ValueError:
            return 0

    def _cm_changed(self, _text):
        mask = self._mask()
        mf, af = self._mf_af()
        why = xc.check_mask(mask, mf, af)
        n = len(xc.mask_channels(mask))
        hop = xc.hop_channels(mask, mf, af)
        text = "%d channels enabled" % n
        if why:
            text += " - " + why
        elif hop:
            text += "; hops on the first %d: %s to %s Hz" % (
                mf, format(int(round(xc.ch_mhz(hop[0]) * 1e6)), ","),
                format(int(round(xc.ch_mhz(hop[-1]) * 1e6)), ","))
        self.cm_count.setText(text)
        self.cm_count.setStyleSheet(WARN if why else DIM)
        self._show_noise()

    def _mf_af(self):
        regs = (self.current or {}).get("pit") or {}
        return (regs.get("MF") or xc.MF_US,
                regs.get("AF") or xc.ALL_CHANNELS)

    def _show_noise(self):
        res = self.noise
        mf, af = self._mf_af()
        hop = set(xc.hop_channels(self._mask(), mf, af))
        off = [n for n in range(xc.CH_COUNT) if n not in hop]
        self.off_marks.setData(x=off, y=[NOISE_FLOOR_DBM + 2] * len(off))
        if not res:
            return
        for bars, key, dx in ((self.pit_bars, "pit", -0.2),
                              (self.car_bars, "car", 0.2)):
            pts = [(n, v) for n, v in enumerate(res.get(key) or [])
                   if v is not None]
            if not pts:
                bars.setOpts(x=[], height=[])
                continue
            x = np.array([n for n, _ in pts], dtype=float) + dx
            y = np.array([v for _, v in pts], dtype=float)
            bars.setOpts(x=x, y0=NOISE_FLOOR_DBM,
                         height=y - NOISE_FLOOR_DBM)
        parts = []
        for key in SIDES:
            pts = [(n, v) for n, v in enumerate(res.get(key) or [])
                   if v is not None]
            if pts:
                worst = max(pts, key=lambda p: p[1])
                parts.append("%s: %d channels, median %d dBm, worst ch %d at "
                             "%d dBm" % (key, len(pts),
                                         int(np.median([v for _, v in pts])),
                                         worst[0], worst[1]))
            else:
                parts.append("%s: no scan" % key)
        note = "; ".join(parts) + "."
        if not res.get("quiet"):
            note += (" The car did not confirm QUIET (older firmware?), so "
                     "its own telemetry is in these numbers.")
        self.noise_note.setText(note)
        self.noise_note.setStyleSheet(DIM if res.get("quiet") else WARN)

    def _hover(self, pos):
        vb = self.plot.getPlotItem().vb
        if not self.plot.sceneBoundingRect().contains(pos):
            return
        x = vb.mapSceneToView(pos).x()
        n = int(round(x))
        if not 0 <= n < xc.CH_COUNT:
            self.plot.setToolTip("")
            return
        hz = int(round(xc.ch_mhz(n) * 1e6))
        text = "channel %d, %s Hz" % (n, format(hz, ","))
        res = self.noise
        for key in SIDES:
            vals = res.get(key) if res else None
            if vals and n < len(vals) and vals[n] is not None:
                text += "\n%s %d dBm" % (key, vals[n])
        mf, af = self._mf_af()
        if n not in xc.hop_channels(self._mask(), mf, af):
            text += ("\nnot hopped on" if not self._mask() >> n & 1 else
                     "\nenabled, but past the first %d, so unused" % mf)
        self.plot.setToolTip(text)

    def _use_quietest(self):
        res = self.noise
        if not res:
            return
        worst = {}
        for key in SIDES:
            for n, v in enumerate(res.get(key) or []):
                if v is not None:
                    worst[n] = max(worst.get(n, -999), v)
        mf, af = self._mf_af()
        mask = xc.quietest_mask(worst, mf, af)
        self.sh["CM"].setText("%X" % mask)
