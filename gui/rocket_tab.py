# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Rocket Telemetry tab: the Live Telemetry tab, minus the car, plus the rocket.

This is deliberately a SUBCLASS of TelemetryWindow rather than a copy of it.
The rocket's ground station speaks the same binary frame format, sends the same
self-describing schema, and wants the same map and the same pyqtgraph plots, so
copying 2500 lines to delete a lap table would have created a second thing to
fix every time the first one changed.

What it changes, and only this:

  * Race Control, Lap Timing and the Laps pane are hidden - there is no pit
    lane in a rocket flight;
  * a Rocket box is inserted under Connection, with one button per flight mode;
  * a Link box reports what the radio is actually doing, and lets the
    frequency, modem preset and transmit power of BOTH boards be changed;
  * the View box loses Reference, Track, X axis and Backfill - all four are
    about laps and the car's SD backfill - and gains a status log;
  * a Record button writes received telemetry to a local file.

It keeps its OWN serial connection. That is not a new idea here: the Device tab
already notes that "Live telemetry has its own connection on the Live Telemetry
tab", and the rocket's ground station is a different board on a different port
from the car. Deliberately NOT wired into `port_guard` / `conn_changed`, which
exist to stop the car's tabs fighting over one port; the rocket is a third
device and has no such conflict.

The firmware side of this is tsl_daq_model_rocket.
"""

import math
import os
import time

from PySide6 import QtCore, QtWidgets

import paths
from telemetry_gui import TelemetryWindow, FIELDS

# Recordings live in their own subdirectory of the ONE data directory, beside
# tracks/, tiles/ and reference_laps/ - see paths.py. Kept apart from the car's
# sample_logs/ because a rocket flight is not a lap session, and a picker that
# mixes them makes the wrong file easy to open.
ROCKET_LOGS = "rocket_logs"


def _nmea(value, is_lat):
    """Decimal degrees -> the DDMM.mmmm + hemisphere the car's logs use.

    The recorded file is read back by telemetry_gui.parse_line, whose latitude
    and longitude columns are "nmea" kind and go through nmea_to_degrees.
    Writing plain decimal degrees there would be silently wrong: 36.586 would
    come back as 0 degrees 36.586 minutes (0.61 degrees), about 36 degrees out.
    """
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return ""
    hemi = ("N" if value >= 0 else "S") if is_lat else ("E" if value >= 0 else "W")
    v = abs(float(value))
    deg = int(v)
    minutes = (v - deg) * 60.0
    return "%.4f%s" % (deg * 100 + minutes, hemi)


class RocketTelemetryWindow(TelemetryWindow):
    """Live telemetry from the rocket, with flight-mode control and recording."""

    # Order matters: it is the RKT_MODE_* order in the firmware, and the
    # buttons read top to bottom as a flight does.
    MODES = ("IDLE", "PREP", "LAUNCH", "CRUISE", "LANDED")

    MODE_HELP = {
        "IDLE":   "Everything asleep. GPS in standby, radio asleep but for a\n"
                  "beacon every 10 s, no position sent. Where it powers on.",
        "PREP":   "On the pad: 1 Hz GPS, 1 Hz position.\n"
                  "Entering PREP captures the reference altitude that LANDED\n"
                  "is judged against, so press it AT the pad.",
        "LAUNCH": "Boost and coast: 5 Hz.\n"
                  "Not 10 Hz - a 44-byte packet is 97.5 ms of airtime, so\n"
                  "10 Hz would need 98% of the air and leave none to listen in.",
        "CRUISE": "Under canopy: back to 1 Hz at full range.",
        "LANDED": "Found-me mode: one position every 10 s, GPS and radio\n"
                  "asleep in between. The mode that has to outlive the others.",
    }

    # Rows in the View box that belong to the car. Reference and X-axis are
    # about laps, Track picks a circuit, Backfill re-requests dropped frames
    # from an SD card the rocket does not have, and it sends no fused position
    # to choose on the map.
    VIEW_ROWS_TO_HIDE = ("ref_combo", "track_combo", "xaxis_combo", "backfill_cb",
                         "map_raw_cb", "map_fused_cb")

    STATUS_MAX_LINES = 400

    def __init__(self):
        # Set before super().__init__, because that calls _build_ui(), which
        # builds widgets whose handlers can reach these.
        self._csv = None
        self._csv_path = None
        self._csv_rows = 0
        # Packet accounting. seq restarts at 0 whenever the rocket reboots, so
        # the baseline is re-taken rather than producing a negative loss.
        self._seq_first = None
        self._seq_last = None
        self._good_at_first = 0
        self._last_status = None
        self._status_repeats = 0
        # Radio configuration. _rf_now is the ground station's last !RADIO,
        # which is the only account of the radio that either board can give us.
        # _rf_dirty means the operator has edited a control, and a !RADIO
        # arriving two seconds later must not overwrite what they just typed.
        # _rf_queue holds over-the-air commands waiting their turn: the ground
        # station has exactly one pending-command slot, so a second command
        # sent now would displace the first.
        self._rf_now = {}
        self._rf_dirty = False
        self._rf_queue = []
        # TelemetryWindow.__init__ takes no parent argument.
        super().__init__()

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        # Build the whole live-telemetry UI, then take away what a rocket does
        # not have and add what it does. Subtracting from the real thing keeps
        # this tab honest: anything added to Live Telemetry shows up here too.
        super()._build_ui()

        outer = self.centralWidget().layout().itemAt(0).widget()

        # --- hide the lap pane ------------------------------------------
        # Found by walking up from the table rather than by index, so that
        # re-ordering the splitter in telemetry_gui.py does not silently hide
        # the plots instead.
        pane = self.lap_table
        while pane is not None and pane.parentWidget() is not outer:
            pane = pane.parentWidget()
        if pane is not None:
            pane.hide()

        # --- hide the car-only control boxes, and find View --------------
        # self.controls, not outer.widget(0): the controls column is wrapped
        # in a QScrollArea (so the window can be made shorter than it), and
        # a QScrollArea has no layout of its own - widget(0).layout() would
        # be None and this would crash on construction.
        side = self.controls.layout()
        view_box = None
        for i in range(side.count()):
            w = side.itemAt(i).widget()
            if not isinstance(w, QtWidgets.QGroupBox):
                continue
            if w.title() in ("Race Control", "Lap Timing"):
                w.hide()
            elif w.title() == "View":
                view_box = w

        # --- prune the View box, and give it the status log --------------
        if view_box is not None:
            self._prune_view(view_box)

        # --- the rocket boxes, directly under Connection -----------------
        side.insertWidget(1, self._build_rocket_control())
        side.insertWidget(2, self._build_link_box())

        self._set_default_channels()
        self.setWindowTitle("Rocket telemetry")

    # The car's defaults are its GPS track plus the fused speed, lateral and
    # longitudinal acceleration and yaw rate - none of which a rocket's ground
    # station sends, since there is no 6-state filter at the other end. These
    # are the channels worth seeing the moment this tab opens instead.
    DEFAULT_CHANNELS = ("latitude", "longitude", "altitude", "speedMph",
                        "numSats", "vbat")

    def _set_default_channels(self):
        """Tick the rocket's channels and untick the car's.

        Signals are blocked while the boxes are set, then the curves are
        rebuilt once. Without that, forty checkbox changes would each fire
        _rebuild_curves and the tab would build its plots forty times before
        showing anything.
        """
        missing = [n for n in self.DEFAULT_CHANNELS if n not in self.channel_boxes]
        for name, entry in self.channel_boxes.items():
            # channel_boxes maps name -> (checkbox, colour).
            cb = entry[0] if isinstance(entry, (tuple, list)) else entry
            want = name in self.DEFAULT_CHANNELS
            if cb.isChecked() != want:
                cb.blockSignals(True)
                cb.setChecked(want)
                cb.blockSignals(False)
        self._rebuild_curves()
        if missing:
            # Say so rather than quietly plotting nothing: a channel renamed in
            # the schema would otherwise look like the default simply not
            # working.
            self._status("channels not found, not plotted: %s" % ", ".join(missing))

    def _prune_view(self, view_box):
        """Drop the car-only rows and add the status log in their place.

        The widgets are HIDDEN, not removed. Inherited code still reads
        self.ref_combo and self.xaxis_combo when it rebuilds curves, so
        deleting them would turn a tidy-up into a crash.
        """
        form = view_box.layout()
        for attr in self.VIEW_ROWS_TO_HIDE:
            w = getattr(self, attr, None)
            if w is None:
                continue
            if isinstance(form, QtWidgets.QFormLayout):
                label = form.labelForField(w)
                if label is not None:
                    label.hide()
            w.hide()

        # Hiding the checkbox is not enough: it defaults to CHECKED, and the
        # backfill timer only tests isChecked(), not whether anyone can see it.
        # So the GUI went on sending "FILL <a> <b>" for every gap in the
        # sequence - and over a radio link gaps are normal, while the rocket
        # has no SD card to re-send from. The ground station answered every
        # one with "!ERR,not supported on the rocket ground link", which then
        # flooded the status log. Turn the behaviour off, not just its control.
        self.backfill_cb.setChecked(False)

        self.status_log = QtWidgets.QPlainTextEdit()
        self.status_log.setReadOnly(True)
        self.status_log.setMaximumBlockCount(self.STATUS_MAX_LINES)
        self.status_log.setMinimumHeight(140)
        self.status_log.setPlaceholderText("status messages from the ground station")
        self.status_log.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 11px;")
        if isinstance(form, QtWidgets.QFormLayout):
            form.addRow(self.status_log)
        else:
            form.addWidget(self.status_log)

    def _build_rocket_control(self):
        box = QtWidgets.QGroupBox("Rocket")
        v = QtWidgets.QVBoxLayout(box)

        self.rkt_mode_label = QtWidgets.QLabel("mode: unknown")
        self.rkt_mode_label.setStyleSheet("font-weight:bold;")
        v.addWidget(self.rkt_mode_label)

        self.rkt_buttons = {}
        for mode in self.MODES:
            btn = QtWidgets.QPushButton(mode.capitalize())
            btn.setToolTip(self.MODE_HELP[mode])
            # default=False keeps the lambda from capturing the loop variable.
            btn.clicked.connect(lambda _checked=False, m=mode: self._send_mode(m))
            v.addWidget(btn)
            self.rkt_buttons[mode] = btn

        # The honest status line. A command is not "done" when the button is
        # pressed - it is done when the ROCKET echoes the nonce back, which can
        # take up to a beacon interval while it is idle.
        self.rkt_status = QtWidgets.QLabel("no rocket heard yet")
        self.rkt_status.setWordWrap(True)
        self.rkt_status.setStyleSheet("color:#909090;")
        v.addWidget(self.rkt_status)
        return box

    def _build_link_box(self):
        """Everything the ground station can actually tell us about the radio.

        Sources, so the limits are visible: !LINK carries last seq, RSSI, SNR,
        good count, bad-CRC count and the age of the last packet; !STATS adds
        foreign and bad-version counts; !VERSION carries the frequency. The
        TRANSMIT power is NOT on the wire - it is a compile-time constant in
        the firmware, the same one on both boards - so it is shown from
        !VERSION as configuration rather than invented as a measurement.
        """
        box = QtWidgets.QGroupBox("Link")
        form = QtWidgets.QFormLayout(box)

        self.lnk_state = QtWidgets.QLabel("no packets yet")
        self.lnk_state.setStyleSheet("font-weight:bold;")
        self.lnk_rssi = QtWidgets.QLabel("-")
        self.lnk_snr = QtWidgets.QLabel("-")
        self.lnk_recv = QtWidgets.QLabel("-")
        self.lnk_lost = QtWidgets.QLabel("-")
        self.lnk_bad = QtWidgets.QLabel("-")
        self.lnk_age = QtWidgets.QLabel("-")
        self.lnk_radio = QtWidgets.QLabel("-")

        form.addRow(self.lnk_state)
        form.addRow("RSSI", self.lnk_rssi)
        form.addRow("SNR", self.lnk_snr)
        form.addRow("Received", self.lnk_recv)
        form.addRow("Lost", self.lnk_lost)
        form.addRow("Bad CRC", self.lnk_bad)
        form.addRow("Last heard", self.lnk_age)
        form.addRow("Radio", self.lnk_radio)
        self.lnk_radio.setToolTip(
            "What THIS board's radio is set to right now, from !RADIO, plus\n"
            "the transmit power the rocket reports in every packet.\n"
            "\n"
            "The rocket's frequency and preset are not reported and do not\n"
            "need to be: two radios that cannot demodulate each other hear\n"
            "nothing at all, so a packet in hand already proves both ends\n"
            "agree on those two. Power is the one setting that can differ\n"
            "while the link still works, which is why it is the one sent.")

        form.addRow(self._build_radio_controls())

        # Recording. Here rather than with the mode buttons because it is about
        # the data coming back, not about the vehicle.
        self.rec_btn = QtWidgets.QPushButton("Record to CSV")
        self.rec_btn.setToolTip(
            "Write every received telemetry row to a file in the GUI's\n"
            "%s/ directory. Format is the car's '$' log, so Lap Analysis\n"
            "and load_log can open it; the rocket-only channels are\n"
            "appended as extra columns." % ROCKET_LOGS)
        self.rec_btn.clicked.connect(self._toggle_record)
        form.addRow(self.rec_btn)
        self.rec_label = QtWidgets.QLabel("not recording")
        self.rec_label.setWordWrap(True)
        self.rec_label.setStyleSheet("color:#909090;")
        form.addRow(self.rec_label)
        return box

    # Fallback only. The real list arrives in !RADIO, so a board built for
    # another band or a newer RadioHead cannot be misdescribed by this file.
    PRESETS_FALLBACK = ("Bw125Cr45Sf128", "Bw500Cr45Sf128", "Bw31_25Cr48Sf512",
                        "Bw125Cr48Sf4096", "Bw125Cr45Sf2048")

    def _build_radio_controls(self):
        """Frequency, preset and power for both boards.

        Two columns, and the distinction between them is the whole point:

          Rocket      goes over the air, and for frequency and preset the
                      GROUND FOLLOWS automatically once the rocket
                      acknowledges. This is the column that keeps the link.
          This board   changes this radio alone, which for frequency or preset
                      deliberately breaks the link. It is how the pair is
                      tested, and it is recoverable because this board is on
                      the end of a USB cable.
        """
        box = QtWidgets.QGroupBox("Radio configuration")
        box.setToolTip(
            "Frequency and preset must MATCH on both boards. Change them in\n"
            "the Rocket column and the ground station follows the rocket\n"
            "automatically; change them in the This-board column and you are\n"
            "deliberately splitting the pair.")
        g = QtWidgets.QGridLayout(box)
        g.setContentsMargins(6, 4, 6, 4)
        g.setHorizontalSpacing(6)

        rkt_hdr = QtWidgets.QLabel("Rocket")
        rkt_hdr.setToolTip("Sent over the air. The ground station follows a\n"
                           "frequency or preset change by itself.")
        own_hdr = QtWidgets.QLabel("This board")
        own_hdr.setToolTip("Applied here at once, and to this board only.")
        for lbl in (rkt_hdr, own_hdr):
            lbl.setStyleSheet("font-weight:bold;")
        g.addWidget(rkt_hdr, 0, 1)
        g.addWidget(own_hdr, 0, 2)

        self.rf_frq_r = QtWidgets.QDoubleSpinBox()
        self.rf_frq_g = QtWidgets.QDoubleSpinBox()
        for w in (self.rf_frq_r, self.rf_frq_g):
            w.setDecimals(1)
            w.setSingleStep(0.1)
            w.setRange(902.0, 928.0)        # replaced by !RADIO's real edges
            w.setValue(915.0)
            w.setSuffix(" MHz")
            w.setToolTip(
                "902-928 MHz is licence-free in the United States. The real\n"
                "limits come from the firmware in !RADIO; 433 MHz needs a\n"
                "different module, a rebuild, and an amateur licence.")

        self.rf_pre_r = QtWidgets.QComboBox()
        self.rf_pre_g = QtWidgets.QComboBox()
        for w in (self.rf_pre_r, self.rf_pre_g):
            w.addItems(["%d %s" % (i, n)
                        for i, n in enumerate(self.PRESETS_FALLBACK)])
            w.setToolTip(
                "Bandwidth, coding rate and spreading factor in one choice.\n"
                "0 and 1 are SF7 and fast. 2, 3 and 4 buy a lot of link\n"
                "budget and cost SECONDS of airtime per packet - at preset 3\n"
                "one telemetry packet is 3.3 s - so the rocket clamps its own\n"
                "transmit interval and listen window to suit, which means the\n"
                "slow presets only make sense in IDLE and LANDED.")

        self.rf_pwr_r = QtWidgets.QSpinBox()
        self.rf_pwr_g = QtWidgets.QSpinBox()
        for w in (self.rf_pwr_r, self.rf_pwr_g):
            w.setRange(5, 23)
            w.setValue(23)
            w.setSuffix(" dBm")
            w.setToolTip(
                "5 to 23 dBm, the PA_BOOST range on an RFM9x. 23 dBm is the\n"
                "most expensive thing the rocket does. Power does NOT have to\n"
                "match between the boards and cannot sever the link, so it is\n"
                "applied at once with no revert - and the rocket reports what\n"
                "actually took effect in every packet.")

        for row, (name, rw, gw) in enumerate((
                ("Frequency", self.rf_frq_r, self.rf_frq_g),
                ("Preset",    self.rf_pre_r, self.rf_pre_g),
                ("Power",     self.rf_pwr_r, self.rf_pwr_g)), start=1):
            g.addWidget(QtWidgets.QLabel(name), row, 0)
            g.addWidget(rw, row, 1)
            g.addWidget(gw, row, 2)

        # Any edit marks the controls dirty, so an incoming !RADIO stops
        # syncing them and cannot move a value out from under the operator.
        for w in (self.rf_frq_r, self.rf_frq_g, self.rf_pwr_r, self.rf_pwr_g):
            w.valueChanged.connect(self._radio_edited)
        for w in (self.rf_pre_r, self.rf_pre_g):
            w.currentIndexChanged.connect(self._radio_edited)

        self.rf_apply = QtWidgets.QPushButton("Apply...")
        self.rf_apply.setToolTip("Shows exactly what will change, and what it\n"
                                 "risks, before anything is sent.")
        self.rf_apply.clicked.connect(self._radio_apply)
        self.rf_def = QtWidgets.QPushButton("Factory defaults...")
        self.rf_def.setToolTip(
            "Both boards back to the values compiled into the firmware.\n"
            "The rocket is commanded first and this board follows only on the\n"
            "acknowledgement, so this board never moves while the rocket has\n"
            "not.")
        self.rf_def.clicked.connect(self._radio_defaults)
        g.addWidget(self.rf_apply, 4, 1)
        g.addWidget(self.rf_def, 4, 2)

        self.rf_state = QtWidgets.QLabel("radio state unknown")
        self.rf_state.setWordWrap(True)
        self.rf_state.setStyleSheet("color:#909090;")
        g.addWidget(self.rf_state, 5, 0, 1, 3)
        return box

    def _radio_edited(self, *_a):
        self._rf_dirty = True

    def _radio_sync(self):
        """Pull the controls back to what the boards actually report.

        Only when the operator has not touched them: a !RADIO arrives on every
        change and on the first packet, and resetting a half-typed frequency
        would be maddening. The Link box's Radio row always shows the truth,
        so nothing is hidden by leaving these alone.
        """
        if self._rf_dirty or not self._rf_now:
            return
        now = self._rf_now

        presets = now.get("presets")
        if presets:
            names = ["%d %s" % (i, n) for i, n in enumerate(presets)]
            for w in (self.rf_pre_r, self.rf_pre_g):
                if [w.itemText(i) for i in range(w.count())] != names:
                    w.blockSignals(True)
                    w.clear()
                    w.addItems(names)
                    w.blockSignals(False)

        fmin, fmax = now.get("fmin"), now.get("fmax")
        dmin, dmax = now.get("dbmmin"), now.get("dbmmax")
        for w in (self.rf_frq_r, self.rf_frq_g):
            if fmin is not None and fmax is not None:
                w.setRange(fmin, fmax)
        for w in (self.rf_pwr_r, self.rf_pwr_g):
            if dmin is not None and dmax is not None:
                w.setRange(int(dmin), int(dmax))

        # The rocket's frequency and preset are not on the wire and do not need
        # to be - receiving anything at all proves both ends hold the same two
        # - so the Rocket column is seeded from this board's values, which IS
        # the rocket's whenever a packet is arriving.
        def put(w, value):
            if value is None:
                return
            w.blockSignals(True)
            if isinstance(w, QtWidgets.QComboBox):
                w.setCurrentIndex(int(value))
            else:
                w.setValue(value)
            w.blockSignals(False)

        put(self.rf_frq_g, now.get("gfreq"))
        put(self.rf_frq_r, now.get("gfreq"))
        put(self.rf_pre_g, now.get("gpreset"))
        put(self.rf_pre_r, now.get("gpreset"))
        put(self.rf_pwr_g, now.get("gdbm"))
        put(self.rf_pwr_r, now.get("rdbm") if now.get("rdbm") is not None
            else now.get("gdbm"))

    def _radio_apply(self):
        """Diff the controls against what the boards report, then confirm."""
        now = self._rf_now
        if not now:
            self._radio_warn(
                "The ground station has not reported its radio yet.\n\n"
                "Connect this tab first; the configuration arrives in !RADIO "
                "as soon as it does.")
            return

        ota, local, lines = [], [], []

        want = self.rf_frq_r.value()
        if abs(want - (now.get("gfreq") or 0.0)) >= 0.05:
            ota.append(("RFREQ %.1f" % want, "frequency"))
            lines.append("    Frequency, BOTH boards   %.1f -> %.1f MHz"
                         % (now.get("gfreq") or 0.0, want))

        want = self.rf_pre_r.currentIndex()
        if want != now.get("gpreset"):
            ota.append(("RPRESET %d" % want, "preset"))
            lines.append("    Preset, BOTH boards      %s -> %s"
                         % (self._preset_name(now.get("gpreset")),
                            self._preset_name(want)))

        want = self.rf_pwr_r.value()
        have = now.get("rdbm")
        if have is None or want != have:
            ota.append(("RPWR %d" % want, "power"))
            lines.append("    Rocket power             %s -> %d dBm"
                         % ("?" if have is None else "%d" % have, want))

        want = self.rf_frq_g.value()
        if abs(want - (now.get("gfreq") or 0.0)) >= 0.05:
            local.append("GFREQ %.1f" % want)
            lines.append("    This board's frequency   %.1f -> %.1f MHz  "
                         "** THIS BOARD ONLY **"
                         % (now.get("gfreq") or 0.0, want))

        want = self.rf_pre_g.currentIndex()
        if want != now.get("gpreset"):
            local.append("GPRESET %d" % want)
            lines.append("    This board's preset      %s -> %s  "
                         "** THIS BOARD ONLY **"
                         % (self._preset_name(now.get("gpreset")),
                            self._preset_name(want)))

        want = self.rf_pwr_g.value()
        if want != now.get("gdbm"):
            local.append("GPWR %d" % want)
            lines.append("    This board's power       %s -> %d dBm"
                         % (now.get("gdbm"), want))

        if not ota and not local:
            self._radio_warn("Nothing to apply - the controls already match "
                             "what both boards report.")
            return

        risky = [k for _c, k in ota if k in ("frequency", "preset")]
        warn = ""
        if risky:
            warn = (
                "\n%s must match on BOTH boards or the two radios cannot "
                "demodulate each other at all - not a weak link, no link.\n"
                "\nThe rocket acknowledges FIRST, applies the change only "
                "once that acknowledgement is on the air, and then reverts to "
                "the factory default in 30 s unless this board reaches it on "
                "the new setting. This board follows the rocket, and gives up "
                "after 45 s - deliberately longer, so the rocket is already "
                "home when it does.\n"
                % (" and ".join(risky).capitalize()))
        if len(ota) > 1:
            warn += ("\nThe ground station holds one command at a time, so "
                     "these go out one after another: each waits for the "
                     "rocket to be heard.\n")
        if any(c.startswith("G") for c in local):
            warn += ("\nA This-board change is applied immediately and to "
                     "this board only. For frequency or preset that splits "
                     "the pair on purpose.\n")

        if not self._radio_confirm("Apply radio changes?",
                                   "\n".join(lines) + "\n" + warn):
            return

        for cmd in local:
            self._send_line(cmd)
        self._rf_queue = [c for c, _k in ota]
        self._rf_dirty = False
        self._radio_pump()

    def _radio_defaults(self):
        now = self._rf_now
        if not now:
            self._radio_warn("The ground station has not reported its radio "
                             "yet, so there is nothing to compare against.")
            return
        body = (
            "    Frequency   %.1f MHz\n"
            "    Power       %s dBm\n"
            "    Preset      %s\n"
            "\nThese are the values compiled into the firmware - the same "
            "constants on both boards.\n"
            "\nThe rocket is commanded first and this board follows only when "
            "the rocket acknowledges, so there is no moment in which this "
            "board has moved and the rocket has not. If the rocket is not "
            "reached, this board stays exactly where it is rather than "
            "stranding it.\n"
            % (now.get("deffreq") or 0.0, now.get("defdbm"),
               self._preset_name(now.get("defpreset"))))
        if not self._radio_confirm("Reset both radios to the factory "
                                   "defaults?", body):
            return
        self._rf_queue = []
        self._rf_dirty = False
        self._send_line("RADIODEF")

    def _preset_name(self, idx):
        if idx is None:
            return "?"
        names = self._rf_now.get("presets") or self.PRESETS_FALLBACK
        try:
            return "%d %s" % (int(idx), names[int(idx)])
        except (ValueError, IndexError):
            return str(idx)

    def _radio_confirm(self, title, body):
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.Warning)
        box.setWindowTitle("Radio")
        box.setText(title)
        box.setInformativeText(body)
        box.setStandardButtons(QtWidgets.QMessageBox.Apply
                               | QtWidgets.QMessageBox.Cancel)
        # Cancel is the default, so a stray Return cannot retune a rocket.
        box.setDefaultButton(QtWidgets.QMessageBox.Cancel)
        return box.exec() == QtWidgets.QMessageBox.Apply

    def _radio_warn(self, text):
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.Information)
        box.setWindowTitle("Radio")
        box.setText(text)
        box.exec()

    def _radio_pump(self):
        """Send the next over-the-air radio command, if any.

        One at a time, because the ground station holds exactly one pending
        command: sending a second now would displace the first and the rocket
        would never hear it.
        """
        if not self._rf_queue:
            return
        cmd = self._rf_queue.pop(0)
        self._status("radio: sending %s (%d more queued)"
                     % (cmd, len(self._rf_queue)))
        self._send_line(cmd)

    # ------------------------------------------------------------- sending
    def _send_line(self, text):
        """Send, but report failure somewhere this tab can actually show it.

        TelemetryWindow reports "not connected - command not sent" into
        `self.lap_status`, which lives inside the Lap Timing box - and this tab
        hides that box. So a command sent from a disconnected Rocket tab went
        out nowhere and said nothing, which is the worst possible behaviour for
        the buttons that arm a rocket.
        """
        if not (self.reader and self.reader.isRunning()):
            self.rkt_status.setText(
                "NOT CONNECTED - nothing was sent. Connect this tab to the "
                "ground station (its own Connection box, above) first.")
            self._status("** not connected - command not sent **")
            return
        super()._send_line(text)

    def _send_mode(self, mode):
        self._send_line("MODE " + mode)
        if self.reader and self.reader.isRunning():
            self.rkt_status.setText(
                "sent MODE %s - waiting for the rocket to acknowledge" % mode)

    # ------------------------------------------------------------- notices
    def _status(self, text):
        """Append a status line, collapsing a message that repeats.

        A single misunderstanding between the GUI and the ground station can
        produce the same line several times a second - a backfill request the
        rocket cannot serve did exactly that - and a log that scrolls one
        message past the top is worse than no log. Repeats are counted and
        summarised when something different finally arrives.
        """
        if getattr(self, "status_log", None) is None:
            return                      # called before the View box was found
        if text == self._last_status:
            self._status_repeats += 1
            return
        if self._status_repeats:
            self.status_log.appendPlainText(
                "          (previous message repeated %d more times)"
                % self._status_repeats)
            self._status_repeats = 0
        self._last_status = text
        self.status_log.appendPlainText(
            "%s  %s" % (time.strftime("%H:%M:%S"), text))

    def _on_notice(self, text):
        """Pick off the rocket's notices, log the rest, then behave as usual."""
        if text.startswith("!RKT,"):
            self._on_rkt_notice(text)
        elif text.startswith("!LINK"):
            self._on_link_notice(text)
        elif text.startswith("!VERSION"):
            self._on_version_notice(text)
        elif text.startswith("!RADIO"):
            self._on_radio_notice(text)

        # The queue of over-the-air radio commands advances on the ground
        # station's own verdict, not on a timer: an ack means that one landed,
        # and "not acknowledged" means the rocket is not hearing us, in which
        # case sending the next is worse than stopping.
        if text.startswith("!CMD,ack"):
            self._radio_pump()
        elif text.startswith("!ERR,command not acknowledged") and self._rf_queue:
            dropped = len(self._rf_queue)
            self._rf_queue = []
            self._status("radio: ABANDONED %d further change(s) - the rocket "
                         "is not acknowledging" % dropped)

        # The status log is for STATUS, not data. !LINK is excluded because it
        # arrives every two seconds and would bury everything that matters; it
        # has the Link box to itself instead. !CH is the schema, thirteen lines
        # at every connect, and equally not status.
        if not text.startswith("!LINK") and not text.startswith("!CH,"):
            self._status(text)

        super()._on_notice(text)

    def _on_version_notice(self, text):
        # !VERSION,<name>,<ver>,ground,<freq>MHz,<n>dBm,pkt<n>
        # Matched by suffix rather than by position, so an older ground station
        # without the dBm field still yields the frequency instead of nothing.
        parts = [p.strip() for p in text.split(",")]
        freq = next((p for p in parts if p.endswith("MHz")), None)
        power = next((p for p in parts if p.endswith("dBm")), None)
        pkt = next((p for p in parts if p.startswith("pkt")), None)
        bits = [b for b in (freq, power, pkt) if b]
        if bits:
            self.lnk_radio.setText(", ".join(bits))

    def _on_radio_notice(self, text):
        """!RADIO,gfreq=915.00,gdbm=23,gpreset=0,rdbm=23,rpending=0,...

        Also carries the band edges, the power limits, the factory defaults and
        the preset names, all read from the firmware rather than assumed here -
        so a board built for another band or against a different RadioHead
        cannot be misrepresented by this file.
        """
        body = text.split(",", 1)[1] if "," in text else ""
        fields = {}
        for part in body.split(","):
            if "=" in part:
                k, _, v = part.partition("=")
                fields[k.strip()] = v.strip()

        # A human sentence rather than key=value: !RADIO is also the reply to
        # RADIODEF, which answers in prose.
        if "gfreq" not in fields:
            return

        def num(key, cast):
            try:
                return cast(fields[key])
            except (KeyError, ValueError):
                return None

        now = {}
        for key, cast in (("gfreq", float), ("gdbm", int), ("gpreset", int),
                          ("rdbm", int), ("rpending", int), ("revertin", int),
                          ("dbmmin", int), ("dbmmax", int), ("fmin", float),
                          ("fmax", float), ("deffreq", float),
                          ("defdbm", int), ("defpreset", int)):
            now[key] = num(key, cast)
        presets = fields.get("presets", "")
        now["presets"] = tuple(p for p in presets.split("|") if p) or None
        self._rf_now = now

        bits = ["%.2f MHz" % now["gfreq"] if now["gfreq"] is not None else "?",
                "%d dBm here" % now["gdbm"] if now["gdbm"] is not None else "?"]
        if now["rdbm"] is not None:
            bits.append("%d dBm rocket" % now["rdbm"])
        bits.append(self._preset_name(now["gpreset"]))
        self.lnk_radio.setText(", ".join(bits))

        # The honest state line. A rocket counting down to a revert is the one
        # thing here worth interrupting someone about.
        if now["rpending"]:
            self.rf_state.setText(
                "ROCKET HAS AN UNCONFIRMED CHANGE - it reverts to the factory "
                "default unless the ground station reaches it")
            self.rf_state.setStyleSheet("color:#c08030; font-weight:bold;")
        elif now["revertin"]:
            self.rf_state.setText(
                "this board reverts in %.0f s unless the rocket is heard"
                % (now["revertin"] / 1000.0))
            self.rf_state.setStyleSheet("color:#c08030; font-weight:bold;")
        else:
            same = (now["gfreq"] is not None and now["deffreq"] is not None
                    and abs(now["gfreq"] - now["deffreq"]) < 0.05
                    and now["gpreset"] == now["defpreset"]
                    and now["gdbm"] == now["defdbm"])
            self.rf_state.setText("factory default" if same
                                  else "changed from the factory default")
            self.rf_state.setStyleSheet("color:#909090;")

        self._radio_sync()

    def _on_link_notice(self, text):
        """!LINK,<seq>,<rssi>,<snr>,<good>,<badcrc>,<age ms>[,<flag>]"""
        parts = text.split(",")
        if len(parts) < 7:
            return

        def num(idx, cast=int):
            try:
                return cast(parts[idx])
            except (ValueError, IndexError):
                return None

        seq = num(1)
        rssi = num(2)
        snr = num(3)
        good = num(4)
        bad = num(5)
        age = num(6)
        flag = parts[7].strip() if len(parts) > 7 else ""

        if flag:
            self.lnk_state.setText(flag)
            self.lnk_state.setStyleSheet("font-weight:bold; color:#c08030;")
        else:
            self.lnk_state.setText("receiving")
            self.lnk_state.setStyleSheet("font-weight:bold; color:#60a060;")

        if rssi is not None:
            self.lnk_rssi.setText("%d dBm" % rssi)
        if snr is not None:
            self.lnk_snr.setText("%d dB" % snr)
        if good is not None:
            self.lnk_recv.setText(str(good))
        if bad is not None:
            self.lnk_bad.setText(str(bad))
        if age is not None:
            self.lnk_age.setText("%.1f s ago" % (age / 1000.0))

        # Loss is computed here rather than read, because nothing on the wire
        # reports it: the ground station counts what arrived and cannot count
        # what did not. seq restarts from 0 when the rocket reboots, so a seq
        # going backwards re-baselines instead of reporting negative loss.
        if seq is not None and good is not None and good > 0:
            if self._seq_first is None or (self._seq_last is not None
                                           and seq < self._seq_last):
                self._seq_first = seq
                self._seq_last = seq
                self._good_at_first = good
            self._seq_last = seq
            expected = seq - self._seq_first + 1
            received = good - getattr(self, "_good_at_first", 0) + 1
            if expected > 0:
                lost = max(0, expected - received)
                self.lnk_lost.setText(
                    "%d of %d  (%.1f%%)" % (lost, expected,
                                            100.0 * lost / expected))

    def _on_rkt_notice(self, text):
        """!RKT,state=PREP,rate=1,ack=12345,pending=0,tries=0"""
        fields = {}
        for part in text[len("!RKT,"):].split(","):
            if "=" in part:
                k, _, val = part.partition("=")
                fields[k.strip()] = val.strip()

        state = fields.get("state", "unknown")
        self.rkt_mode_label.setText("mode: %s" % state)

        # Highlight whichever mode the rocket says it is in - its word, not
        # ours. A button that looks pressed because it was clicked would be
        # exactly the lie this status line exists to avoid.
        for mode, btn in self.rkt_buttons.items():
            btn.setStyleSheet(
                "font-weight:bold; background:#2d5a2d;" if mode == state else "")

        pending = fields.get("pending", "0")
        tries = fields.get("tries", "0")
        if pending not in ("0", ""):
            self.rkt_status.setText(
                "command %s outstanding, %s attempt(s) so far" % (pending, tries))
        elif state == "unknown":
            self.rkt_status.setText("no rocket heard yet")
        else:
            self.rkt_status.setText("acknowledged (ack=%s)" % fields.get("ack", "?"))

    # ----------------------------------------------------------- recording
    def _toggle_record(self):
        if self._csv is not None:
            self._stop_record()
        else:
            self._start_record()

    def _start_record(self):
        # paths.write_dir(), NOT os.path.abspath() of a bare name. abspath
        # resolves against the current working directory - whatever launched
        # the app, which for the frozen build is whatever a shortcut's
        # "Start in" field says and may not be writable at all. Every other
        # writer here goes through paths, so that the one data directory
        # beside the code is both where things are written and where they are
        # read back from; the long note at the top of paths.py has what went
        # wrong the last time a file landed somewhere nobody could see.
        name = time.strftime("rocket_%Y%m%d_%H%M%S.csv")
        path = os.path.join(paths.data_dir(), ROCKET_LOGS, name)
        try:
            # write_dir() creates the directory, so this covers a read-only
            # install too - in which case TSL_DAQ_DATA is the answer, and the
            # message says so rather than leaving the user to guess.
            path = os.path.join(paths.write_dir(ROCKET_LOGS), name)
            fh = open(path, "w", encoding="utf-8", newline="")
        except OSError as exc:
            self.rec_label.setText(
                "could not open %s: %s\n"
                "If this install is read-only, set TSL_DAQ_DATA to a "
                "writable directory." % (path, exc))
            self._status("** recording failed: %s **" % exc)
            return

        # A '#' header: read_log only looks at lines starting with '$', so this
        # documents the columns for a human without breaking the reader.
        names = [n for n, _k in FIELDS]
        fh.write("# tsl_daq_model_rocket ground station recording, %s\n"
                 % time.strftime("%Y-%m-%d %H:%M:%S"))
        fh.write("# car '$' log format: columns are telemetry_gui.FIELDS in order,\n")
        fh.write("# blank where the rocket has no such sensor. latitude and\n")
        fh.write("# longitude are NMEA DDMM.mmmm+hemisphere, as parse_line expects.\n")
        fh.write("# rocket-only channels are appended after the car's columns and\n")
        fh.write("# are ignored by read_log:\n")
        fh.write("# %s,%s\n" % (",".join(names), ",".join(self.EXTRA_COLS)))
        fh.flush()

        self._csv = fh
        self._csv_path = path
        self._csv_rows = 0
        self.rec_btn.setText("Stop recording")
        self.rec_label.setText("recording to %s" % path)
        self._status("recording to %s" % path)

    def _stop_record(self):
        if self._csv is None:
            return
        try:
            self._csv.close()
        except OSError:
            pass
        self.rec_btn.setText("Record to CSV")
        self.rec_label.setText("saved %d rows to %s" % (self._csv_rows, self._csv_path))
        self._status("stopped recording: %d rows to %s"
                     % (self._csv_rows, self._csv_path))
        self._csv = None

    # Channels the rocket sends that the car's log format has no column for.
    EXTRA_COLS = ("rssi", "snr", "hdop", "vbat", "mode")

    def _on_row(self, row):
        if self._csv is not None:
            self._write_row(row)
        super()._on_row(row)

    def _write_row(self, row):
        def fmt(name, kind):
            value = row.get(name)
            if value is None or (isinstance(value, float) and math.isnan(value)):
                return ""
            if kind == "text":
                return ""
            if kind == "nmea":
                return _nmea(value, name == "latitude")
            return "%g" % value

        cols = [fmt(n, k) for n, k in FIELDS]
        cols += [fmt(n, "float") for n in self.EXTRA_COLS]
        try:
            self._csv.write("$" + ",".join(cols) + "\n")
            self._csv_rows += 1
            # Flushed every row on purpose. This is flight data being recorded
            # from a vehicle that may not come back, and a buffer lost to a
            # crash or an unplugged cable is the whole point of recording it.
            self._csv.flush()
        except OSError as exc:
            self._status("** write failed, recording stopped: %s **" % exc)
            self._csv = None
            self.rec_btn.setText("Record to CSV")
            self.rec_label.setText("write failed: %s" % exc)

    def closeEvent(self, event):
        self._stop_record()
        super().closeEvent(event)
