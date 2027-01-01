# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""One place that decides what unit every channel is displayed in.

The GUI used to show whatever unit each channel happened to be stored in, which
mixed m/s with mph, m/s^2 with g, and raw sensor counts with engineering units
on the same axes. That is not cosmetic: `fused_speed` (m/s) plotted against
`speedMph` (mph) looks like a broken estimator rather than a unit mismatch, and
it was reported as exactly that.

So the house units are fixed here: **mph, degrees, g, deg/s, metres, decimal
degrees**, and nothing else reaches a plot or a readout.

CONVERSION HAPPENS AT DISPLAY TIME ONLY. `self.data` and the estimator stay in
their native units, because the filters, the lap engine and the fusion code all
have thresholds and process-noise values expressed in them - converting at the
source would mean auditing every one of those. The cost is that every place
which draws a number has to ask this module first, which is the point.
"""

import numpy as np

G0 = 9.80665
MPH_PER_MS = 2.2369362920544

# Counts to g, per axis. These are the MEASURED scales, the same ones compiled
# into the firmware as FUSE_ACCEL_* - so a raw count channel displayed in g
# reads the same number the fused channels do, which is the whole point of
# showing a unit at all.
COUNTS_PER_G = (8257.3, 8236.0, 8238.3)
GYRO_COUNTS_PER_DPS = 65.5

# name -> (unit label, multiplier). A channel absent from this table is shown
# as-is with no unit, which is correct for counters and flags.
_T = {}


def _add(names, unit, scale=1.0):
    for n in names:
        _T[n] = (unit, scale)


# ---- already in house units ------------------------------------------------
_add(("speedMph", "fusedSpeed", "pitSpeed"), "mph")
_add(("heading", "fused_heading", "fused_roll", "fused_pitch", "fused_yaw"), "deg")
_add(("latitude", "longitude", "fusedLat", "fusedLon"), "deg")
_add(("altitude", "fusedAlt", "fused_posE", "fused_posN", "fused_posU",
      "lapDist", "lapDistOsm"), "m")
_add(("fusedRollRate", "fusedPitchRate", "fusedYawRate",
      "fused_rollRate", "fused_pitchRate", "fused_yawRate"), "deg/s")
_add(("uptime", "imuSampleUtc", "lapElapsed", "lapDeltaBest", "lapPredicted",
      "lapBest", "deltaBest", "predictedLap", "bestLap", "lapElapsedS",
      "deltaBestOsm"), "s")
_add(("gpsTime",), "hhmmss")

# ---- converted -------------------------------------------------------------
# m/s -> mph. This is the one that was reported: fused_speed in m/s sitting on
# the same axis as speedMph in mph, differing by a factor of 2.2369.
_add(("fused_speed", "fused_velE", "fused_velN", "fused_velU"), "mph", MPH_PER_MS)

# m/s^2 -> g
_add(("fused_accelLong", "fused_accelLat", "fused_accelVert",
      "fusedAccLong", "fusedAccLat"), "g", 1.0 / G0)

# ---- the phone app's log (phone_log.py), in the phone's own axes -----------
_add(("phoneAccelX", "phoneAccelY", "phoneAccelZ"), "g", 1.0 / G0)
_add(("phoneGyroX", "phoneGyroY", "phoneGyroZ"), "deg/s", 180.0 / np.pi)
_add(("phoneLat", "phoneLon", "phoneCourse", "phoneHeading", "phoneRoll",
      "phonePitch"), "deg")
_add(("phoneSpeed",), "mph")
_add(("phoneClimb",), "mph", MPH_PER_MS)
_add(("phoneAccLong", "phoneAccLat", "phoneAccVert"), "g", 1.0 / G0)
_add(("phoneYawRate", "phoneRollRate", "phonePitchRate"), "deg/s")
_add(("gpsAccuracy", "phoneAlt"), "m")
_add(("signalL1", "signalL5"), "dB-Hz")
_add(("batteryPct",), "%")

# raw counts -> engineering units, per axis for the accelerometer
for _i, _ax in enumerate("XYZ"):
    _T["accel" + _ax] = ("g", 1.0 / COUNTS_PER_G[_i])
    _T["gyro" + _ax] = ("deg/s", 1.0 / GYRO_COUNTS_PER_DPS)
    _T["mag" + _ax] = ("counts", 1.0)

_add(("encoder", "analogIn"), "counts")

# ---- the radio link, added 2026-11-10 -------------------------------------
# Binary channel ids 47-50, from tsl_daq_model_rocket's ground station. Already
# in house units - there is no house unit for a received signal strength, and
# dBm and dB are what the radio reports. Listed anyway rather than left to the
# "absent means no unit" default, because an unlabelled -97 beside an
# unlabelled -8.5 is two numbers with no way to tell which is which.
_add(("rssi",), "dBm")
_add(("snr",), "dB")
_add(("vbat",), "V")
# hdop is dimensionless on purpose: it is a geometry factor, not a distance, and
# giving it metres would invite reading it as an error radius. An empty unit is
# what the "absent from this table" default already produces, so this line
# changes nothing and is here only to record that the omission is a decision
# rather than an oversight.
_add(("hdop",), "")


# ---- which filter produced a fused channel --------------------------------
# The car's six-state filter runs on the Due and its output is logged in the
# CSV as `fusedXxx`. The PC's twenty-four-state filter is computed afterwards
# from the raw channels and is named `fused_xxx`. Everything else has no
# filter behind it and gets no tag.
SRC_CAR = "car 6-state"
SRC_PC = "PC 24-state"
SRC_PHONE = "phone 23-state"
_PHONE = ("phoneLat", "phoneLon", "phoneAlt", "phoneSpeed", "phoneCourse",
          "phoneHeading", "phoneRoll", "phonePitch", "phoneAccLong",
          "phoneAccLat", "phoneAccVert", "phoneYawRate", "phoneRollRate",
          "phonePitchRate", "phoneClimb")
# fusedAlt is the exception and it is worth being honest about: a six-state
# filter has no inertial vertical channel, so this is a two-state filter on GPS
# altitude alone, not a fused one. The firmware says so where it computes it.
_SRC = {"fusedAlt": "car, GPS alt filter"}


def source(name):
    """Which filter produced `name`, or "" for a channel that is not fused."""
    if name in _SRC:
        return _SRC[name]
    if name in _PHONE:
        return SRC_PHONE
    if name.startswith("fused_"):
        return SRC_PC
    if name.startswith("fused"):
        return SRC_CAR
    return ""


def unit(name):
    """Display unit for a channel, or "" when it has none."""
    return _T.get(name, ("", 1.0))[0]


def scale(name):
    """Multiplier from the stored value to the display unit."""
    return _T.get(name, ("", 1.0))[1]


def label(name):
    """Channel name, its unit, and which filter produced it.

    `fusedSpeed (mph, car 6-state)` against `fused_speed (mph, PC 24-state)` -
    which is the whole point, because the two names differ by an underscore and
    the two numbers can differ by thousands of mph.
    """
    bits = [b for b in (unit(name), source(name)) if b]
    return "%s (%s)" % (name, ", ".join(bits)) if bits else name


def axis_label(name):
    """Left-axis text: the channel and its filter, with the unit passed apart.

    pyqtgraph takes the text and the unit as separate arguments and renders
    `text (unit)` itself, so the unit must NOT be folded in here or it appears
    twice.
    """
    src = source(name)
    return "%s (%s)" % (name, src) if src else name


def convert(name, values):
    """Stored values in display units. Returns the input untouched at scale 1."""
    s = scale(name)
    if s == 1.0:
        return values
    return np.asarray(values, float) * s


def axis(name):
    """(text, units) for pyqtgraph's setLabel, which wants them separately."""
    return name, unit(name)


def plain_axes(plot_item):
    """Show the unit this module chose, not an SI-prefixed version of it.

    pyqtgraph re-scales any axis that has a unit string: it picks an SI prefix
    from the axis range and divides the tick values to match. On real logs that
    turned g into "mg", m into "km", s into "ks" - and, because it applies the
    rule to any unit string at all, deg into "kdeg", hhmmss into "khhmmss" and
    mph into "kmph", which reads as km/h, a different unit entirely.

    The whole point of this module is that one place decides the unit. An axis
    that silently shifts the decimal point afterwards defeats that, and a
    reading in mg next to one in g is exactly the kind of mismatch the house
    units exist to prevent. So every axis in the GUI is created through here.

    Returns the plot item, so it can wrap a constructor call.
    """
    for side in ("left", "right", "top", "bottom"):
        ax = plot_item.getAxis(side)
        if ax is not None:
            ax.enableAutoSIPrefix(False)
    return plot_item
