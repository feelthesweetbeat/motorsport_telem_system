# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Reads the phone app's own log ("Log phone GPS + IMU") for the lap tools.

The file is nothing like the car's CSV: every line is one reading, its first
letter says of what, each at its own rate (filter 100 Hz, GPS 1 Hz). PhoneLog.kt in android/ writes it and its '#' lines describe it.

What comes out is what the other tabs work on, one array per channel on one
time axis. Nothing is estimated here. Since app 0.33 the phone logs what its
own filter made of the drive (F lines, 100 a second from 0.34), and that is the position
laps are timed from, as on the phone.

Where there is none - older logs, before the filter has started, after 5 s
without GPS - the path between the 1 Hz fixes is the smooth curve that has the
position, speed and course of the fix at each end: the same curve, with the
same limits, as the app's FixCurve.kt. Gaps over MAX_GAP_S stay empty.

The filter's clock is the sensors'. It finds out how much later the GPS stamps
its fixes, and with that known the fixes are moved back onto the same clock.

Apps before 0.34 also logged the raw IMU at 200 Hz (A and W).

Accelerometer and gyro are in the PHONE's axes, not the car's, hence their own
channel names. The car's frames (C) and the phone's laps (L) are not read.
"""

import os

import numpy as np

from laptiming import metres_per_degree

# FixCurve.kt's limits.
MAX_GAP_S = 2.5
MAX_ERROR_M = 25.0
SLOW_MPS = 3.0
STEP_S = 0.05
MPS = 0.44704

# The filter's outputs as channels, and the column of an F line each is in.
FILTER = {"phoneLat": 1, "phoneLon": 2, "phoneAlt": 3, "phoneSpeed": 4,
          "phoneCourse": 5, "phoneHeading": 6, "phoneRoll": 7, "phonePitch": 8,
          "phoneAccLong": 9, "phoneAccLat": 10, "phoneYawRate": 11,
          "phoneAccVert": 13, "phoneRollRate": 14, "phonePitchRate": 15,
          "phoneClimb": 16}
LAG = 12
FILTER_GAP_S = 0.25         # they come every 0.01 s, in app 0.33 every 0.05

HOLD_S = 3.0                # a satellite reading counts this long

# Readings that are counts or states: plotted, never filtered.
UNFILTERED = ("gpsAccuracy", "numSats", "satsHeard", "signalL1", "signalL5",
              "batteryPct")


def is_phone_log(path):
    """Does the file start as the app starts one?"""
    try:
        with open(path, "rb") as fh:
            return fh.read(64).lstrip(b"\xef\xbb\xbf").startswith(b"# TSL BT Dash")
    except OSError:
        return False


def _num(text):
    try:
        return float(text)
    except ValueError:
        return np.nan


class PhoneLog:
    """The lines of a log by kind: arrays of (seconds since the start, values...)."""

    def __init__(self, kinds):
        firsts = [v[0][0] for v in kinds.values() if v]
        start = min(firsts) if firsts else 0
        self.kinds = {}
        for k, rows in kinds.items():
            a = np.array([[(r[0] - start) / 1e9] + r[1:] for r in rows], float)
            if len(a):
                # Forward in time only, whatever a phone's clock did.
                a = a[a[:, 0] > np.r_[-np.inf, np.maximum.accumulate(a[:, 0])[:-1]]]
            self.kinds[k] = a

        g, f = self.kinds["G"], self.kinds["F"]
        if len(g) and len(f):
            g[:, 0] -= np.interp(g[:, 0], f[:, 0], np.nan_to_num(f[:, LAG]))
        self.fixes = len(g)
        if len(g):
            # columns: t utc lat lon alt acc speed speedAcc course courseAcc
            g = g[np.isfinite(g[:, [2, 3, 6]]).all(axis=1)
                  & ~(g[:, 5] > MAX_ERROR_M)]
        self.used = len(g)
        self.g = g

    @property
    def duration(self):
        return max((a[-1, 0] for a in self.kinds.values() if len(a)), default=0.0)

    def path(self, t):
        """{latitude, longitude, altitude, speedMph, heading} at times `t`."""
        g, t = self.g, np.asarray(t, float)
        out = {k: np.full(len(t), np.nan) for k in
               ("latitude", "longitude", "altitude", "speedMph", "heading")}
        if len(g) < 2:
            return out
        k = np.clip(np.searchsorted(g[:, 0], t, side="right") - 1, 0, len(g) - 2)
        ok = ((t >= g[k, 0]) & (t <= g[k + 1, 0])
              & (g[k + 1, 0] - g[k, 0] <= MAX_GAP_S))
        k = k[ok]
        a, b = g[k], g[k + 1]
        s = b[:, 0] - a[:, 0]
        z = (t[ok] - a[:, 0]) / s
        m_lat, m_lon = metres_per_degree(float(np.median(g[:, 2])))
        e = (b[:, 3] - a[:, 3]) * m_lon
        n = (b[:, 2] - a[:, 2]) * m_lat

        def way(f):
            """Metres covered at that fix's velocity; straight on at a crawl."""
            c = np.radians(f[:, 8])
            straight = ~np.isfinite(c) | (f[:, 6] < SLOW_MPS)
            return (np.where(straight, e, f[:, 6] * s * np.sin(c)),
                    np.where(straight, n, f[:, 6] * s * np.cos(c)))

        (ae, an), (be, bn) = way(a), way(b)
        ha, hb, h = z * (1 - z) ** 2, z * z * (z - 1), z * z * (3 - 2 * z)
        out["latitude"][ok] = a[:, 2] + (ha * an + h * n + hb * bn) / m_lat
        out["longitude"][ok] = a[:, 3] + (ha * ae + h * e + hb * be) / m_lon
        out["altitude"][ok] = a[:, 4] + (b[:, 4] - a[:, 4]) * z
        out["speedMph"][ok] = (a[:, 6] + (b[:, 6] - a[:, 6]) * z) / MPS
        turn = (b[:, 8] - a[:, 8] + 180.0) % 360.0 - 180.0
        out["heading"][ok] = (a[:, 8] + turn * z) % 360.0
        return out

    def filtered(self, t):
        """{channel: array} of the phone's filter at times `t`; {} if not logged."""
        f, t = self.kinds["F"], np.asarray(t, float)
        if len(f) < 2:
            return {}
        k = np.clip(np.searchsorted(f[:, 0], t, side="right") - 1, 0, len(f) - 2)
        ok = ((t >= f[k, 0]) & (t <= f[k + 1, 0])
              & (f[k + 1, 0] - f[k, 0] <= FILTER_GAP_S))
        a, b = f[k[ok]], f[k[ok] + 1]
        z = (t[ok] - a[:, 0]) / (b[:, 0] - a[:, 0])
        out = {}
        for name, col in FILTER.items():
            step = b[:, col] - a[:, col]
            if name in ("phoneCourse", "phoneHeading"):
                step = (step + 180.0) % 360.0 - 180.0
            v = a[:, col] + step * z
            if name in ("phoneCourse", "phoneHeading"):
                v %= 360.0
            elif name == "phoneSpeed":
                v /= MPS
            out[name] = np.full(len(t), np.nan)
            out[name][ok] = v
        return {k: v for k, v in out.items() if np.isfinite(v).any()}

    def positions(self):
        """Time, latitude, longitude and speed every STEP_S, for the Track Editor.

        The filter's where there is one, else the path through the fixes.
        """
        ends = [x for a in (self.g, self.kinds["F"]) if len(a) > 1
                for x in (a[0, 0], a[-1, 0])]
        if not ends:
            return np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0)
        t = np.arange(min(ends), max(ends) + STEP_S / 2, STEP_S)
        p = self.path(t)
        p.update(self.filtered(t))
        return (t,) + best_position(p)

    def _times(self):
        grid, f = np.arange(0.0, self.duration, STEP_S), self.kinds["F"]
        if len(f):
            k = np.searchsorted(f[:, 0], grid)
            near = np.minimum(np.abs(grid - f[np.maximum(k - 1, 0), 0]),
                              np.abs(grid - f[np.minimum(k, len(f) - 1), 0]))
            grid = np.sort(np.r_[grid[near > STEP_S], f[:, 0]])
        return grid

    def channels(self):
        """{name: array} without the filter's; `uptime` is the axis.

        One value per accelerometer reading; without those, one for each of the
        filter's and every STEP_S where it has none.
        """
        acc, gyr = self.kinds["A"], self.kinds["W"]
        base = acc if len(acc) else gyr
        t = base[:, 0] if len(base) else self._times()
        out = {"uptime": t}
        out.update(self.path(t))
        for name, a in (("phoneAccel", acc), ("phoneGyro", gyr)):
            for i, axis in enumerate("XYZ", 1):
                if len(a):
                    # A phone that reads both at once gives its gyro unchanged here.
                    out[name + axis] = np.interp(t, a[:, 0], a[:, i],
                                                 left=np.nan, right=np.nan)

        def hold(name, a, col, last=HOLD_S):
            if not len(a) or not len(t):
                return
            k = np.searchsorted(a[:, 0], t, side="right") - 1
            v = a[np.maximum(k, 0), col].copy()
            v[(k < 0) | (t - a[np.maximum(k, 0), 0] > last)] = np.nan
            out[name] = v

        # Every fix's own claim, those too poor to use included: that is when it matters.
        hold("gpsAccuracy", self.kinds["G"], 5)
        hold("numSats", self.kinds["S"], 2)
        hold("satsHeard", self.kinds["S"], 4)
        hold("signalL1", self.kinds["S"], 5)
        hold("signalL5", self.kinds["S"], 6)
        hold("batteryPct", self.kinds["B"], 1, np.inf)
        return {k: v for k, v in out.items() if np.isfinite(v).any()}


def best_position(data):
    """(latitude, longitude, speedMph) to time laps by, from a dict of channels."""
    lat = data.get("phoneLat")
    names = (("latitude", "phoneLat"), ("longitude", "phoneLon"),
             ("speedMph", "phoneSpeed"))
    if lat is None:
        return tuple(data.get(a) for a, _b in names)
    use = np.isfinite(lat) & np.isfinite(data["phoneLon"])
    nothing = np.full(len(lat), np.nan)
    return tuple(np.where(use, data[b], data.get(a, nothing)) for a, b in names)


# kind -> values kept after the time. Older apps write fewer; the rest is NaN.
_WIDTH = {"A": 3, "W": 3, "G": 9, "S": 6, "B": 3, "F": 16}


def read_phone_log(path, progress=None):
    """A PhoneLog, or None if `progress` (as read_log's) returned False."""
    total = max(1, os.path.getsize(path))
    kinds = {k: [] for k in _WIDTH}
    done = kept = lines = 0
    with open(path, "rb") as fh:
        for raw in fh:
            done += len(raw)
            lines += 1
            if progress is not None and not lines & 8191:
                if progress(done, total, kept) is False:
                    return None
            if raw[1:2] != b",":
                continue
            p = raw.decode("ascii", "replace").rstrip().split(",")
            width = _WIDTH.get(p[0])
            if width is None:
                continue
            try:
                ns = int(p[1])
            except ValueError:
                continue
            v = [_num(x) for x in p[2:2 + width]]
            # Cut off where the app was killed: a sensor line needs all three axes.
            if len(v) < 3 or (width == 3 and not np.isfinite(v[0] + v[1] + v[2])):
                continue
            kinds[p[0]].append([ns] + v + [np.nan] * (width - len(v)))
            kept += 1
    if progress is not None:
        progress(total, total, kept)
    return PhoneLog(kinds)
