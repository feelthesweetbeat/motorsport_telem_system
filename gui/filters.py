# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Outlier filtering for telemetry logs, parameterised and reportable.

Built against a real testbed session (TLM004_testbed_track.CSV), whose problems
were NOT statistical noise but three specific defects:

1. **No-fix sentinel.** With no satellite lock the GPS emits a fixed default
   position - 2400.0000N / 12100.0000E in this log - which the parser happily
   converts to 24N, 121E. 5.6% of that session. It looks like a real fix.
2. **Spliced NMEA sentences.** Fields such as `12100$GPGGAE` appear, where a
   sentence boundary was lost and the next sentence's header ended up inside a
   field. These yield absurd values: longitude +10445, altitude 5.4e6,
   speed 3.4e6 knots, a position step of 973,000 km.
3. **Truncated records**, e.g. a bare `$76` followed by the remainder of the
   line.

So the filters here are plausibility- and jump-based rather than purely
statistical: a 5% contamination of wildly wrong values would drag a mean or a
standard deviation badly, which is why every test below is median/MAD-based.

Nothing is deleted - rejected samples become NaN. The plots use
connect="finite" so gaps show as gaps, and lap timing skips them.
"""

import numpy as np


class FilterSettings:
    """Parameters for the filter chain. All limits are inclusive."""

    def __init__(self):
        self.gps_plausibility = True     # drop fixes far from the session median
        self.gps_radius_km = 20.0
        self.gps_teleport = True         # drop steps implying an absurd speed
        self.max_speed_kn = 200.0
        self.range_limits = True         # per-channel physical bounds
        self.hampel = True               # robust spike removal
        self.hampel_window = 7           # samples, odd
        self.hampel_sigmas = 6.0         # scaled MADs from the local median
        self.lowpass = False             # zero-phase smoothing, opt-in
        self.lowpass_hz = 5.0            # -3 dB cutoff
        self.lowpass_passes = 1          # forward+backward pairs; 2 is steeper
        self.lowpass_gps = False         # also smooth lat/lon (shifts lap times)

    def to_dict(self):
        return {k: v for k, v in vars(self).items()}

    def update(self, **kw):
        for k, v in kw.items():
            if hasattr(self, k):
                setattr(self, k, v)


# Physical bounds. Deliberately generous - these catch corruption, not
# aggressive driving. None means "no bound on that side".
RANGE_LIMITS = {
    "latitude":   (-90.0, 90.0),
    "longitude":  (-180.0, 180.0),
    "altitude":   (-500.0, 9000.0),      # metres
    "speedMph":   (0.0, 300.0),
    "heading":    (0.0, 360.0),
    "accelX":     (-32768.0, 32767.0),   # raw counts, int16 by construction
    "accelY":     (-32768.0, 32767.0),
    "accelZ":     (-32768.0, 32767.0),
    "gyroX":      (-32768.0, 32767.0),
    "gyroY":      (-32768.0, 32767.0),
    "gyroZ":      (-32768.0, 32767.0),
    "magX":       (-32768.0, 32767.0),
    "magY":       (-32768.0, 32767.0),
    "magZ":       (-32768.0, 32767.0),
}


def hampel_mask(v, window=7, sigmas=6.0):
    """True where a sample is a spike against its local median.

    Median/MAD within a sliding window, which is why it survives the ~5%
    contamination in these logs where a mean/std test would not.
    """
    v = np.asarray(v, float)
    n = len(v)
    half = max(1, int(window) // 2)
    bad = np.zeros(n, bool)
    finite = np.isfinite(v)
    if finite.sum() < 2 * half + 1:
        return bad
    # Strided windows via padding, so this stays vectorised over the session.
    pad = np.pad(v, half, mode="edge")
    cols = np.lib.stride_tricks.sliding_window_view(pad, 2 * half + 1)
    med = np.nanmedian(cols, axis=1)
    mad = np.nanmedian(np.abs(cols - med[:, None]), axis=1)
    scale = 1.4826 * mad
    with np.errstate(invalid="ignore"):
        bad = finite & (scale > 0) & (np.abs(v - med) > sigmas * scale)
    return bad


def lowpass_zero_phase(v, fs, cutoff_hz, passes=1):
    """Single-pole low-pass run forwards then backwards: zero phase lag.

    A causal filter delays the signal by its group delay, which on telemetry
    shifts every feature later in the lap and would bias anything measured
    against distance. Running the same filter backwards over the result applies
    an equal and opposite delay, so the phase cancels exactly - the standard
    filtfilt trick. The amplitude response is applied twice, so the effective
    order is double and the real -3 dB point is a little below `cutoff_hz`.

    Written out by hand rather than using scipy, which is not installed here.
    Gaps are bridged before filtering and restored afterwards, so a dropout does
    not smear across the signal but also does not poison everything downstream
    of it the way a raw NaN would.
    """
    v = np.asarray(v, float)
    n = len(v)
    if n < 3 or cutoff_hz <= 0 or fs <= 0 or cutoff_hz >= fs / 2.0:
        return v.copy()

    finite = np.isfinite(v)
    if finite.sum() < 3:
        return v.copy()

    # bridge gaps so the recursion stays finite
    idx = np.arange(n)
    work = np.interp(idx, idx[finite], v[finite])

    dt = 1.0 / fs
    rc = 1.0 / (2.0 * np.pi * cutoff_hz)
    a = dt / (rc + dt)

    for _ in range(max(1, int(passes))):
        # forward
        y = np.empty(n)
        acc = work[0]
        for i in range(n):
            acc += a * (work[i] - acc)
            y[i] = acc
        # backward over the result - this is what cancels the phase
        acc = y[-1]
        for i in range(n - 1, -1, -1):
            acc += a * (y[i] - acc)
            y[i] = acc
        work = y

    work[~finite] = np.nan        # keep real gaps as gaps
    return work


def sample_rate(data, default=40.0):
    """Median sample rate from the uptime column."""
    t = data.get("uptime")
    if t is None:
        return default
    t = np.asarray(t, float)
    dt = np.diff(t[np.isfinite(t)])
    dt = dt[dt > 0]
    if dt.size < 10:
        return default
    med = float(np.median(dt))
    return 1.0 / med if med > 0 else default


def apply_filters(data, settings, lat_key="latitude", lon_key="longitude",
                  generic=()):
    """Filter a {channel: array} dict in place-safe fashion.

    Returns (filtered_dict, report) where report maps a description to the
    number of samples it rejected. Rejected samples become NaN.

    `generic` names channels read from a log's own header that this schema
    knows nothing about. They are carried through UNTOUCHED, for the same
    reason fixQual and numSats already skip the low-pass: nothing here knows
    what the channel measures, so there is no basis for calling a sample a
    spike, and smoothing an enum (the rocket's `mode`, 1 or 2) produces a 1.4
    that was never in the file. Plot them; do not process them.
    """
    generic = set(generic)
    out = {k: np.array(v, float, copy=True) for k, v in data.items()}
    report = {}
    n = len(next(iter(out.values()))) if out else 0
    if n == 0:
        return out, report

    def reject(mask, label, keys):
        count = int(np.count_nonzero(mask))
        if count:
            for k in keys:
                if k in out:
                    out[k][mask] = np.nan
            report[label] = report.get(label, 0) + count

    lat = out.get(lat_key)
    lon = out.get(lon_key)
    gps_keys = [k for k in (lat_key, lon_key, "altitude", "speedMph", "heading")
                if k in out]

    # 1. Per-channel physical bounds. Catches the spliced-sentence garbage
    #    (longitude +10445, altitude 5.4e6, speed 3.4e6 kn) outright.
    if settings.range_limits:
        for key, (lo, hi) in RANGE_LIMITS.items():
            if key not in out:
                continue
            v = out[key]
            with np.errstate(invalid="ignore"):
                bad = np.isfinite(v) & ((v < lo) | (v > hi))
            reject(bad, "outside physical range", [key])

    # 2. Positions far from where the session actually happened. This is what
    #    removes the no-fix sentinel (24N/121E), which is individually
    #    plausible as a coordinate and only absurd in context.
    if settings.gps_plausibility and lat is not None and lon is not None:
        ok = np.isfinite(lat) & np.isfinite(lon) & (lat != 0) & (lon != 0)
        if ok.sum() > 10:
            mlat, mlon = np.median(lat[ok]), np.median(lon[ok])
            # crude but adequate: degrees -> km near the session
            dy = (lat - mlat) * 111.32
            dx = (lon - mlon) * 111.32 * np.cos(np.radians(mlat))
            with np.errstate(invalid="ignore"):
                far = np.isfinite(dx) & np.isfinite(dy) & \
                      (np.hypot(dx, dy) > settings.gps_radius_km)
            reject(far, "GPS far from session (no-fix sentinel)", gps_keys)

    # 3. Teleports: a step between consecutive fixes implying a speed no car
    #    reaches. Catches single-sample position glitches the radius test
    #    misses because they are still "nearby".
    if settings.gps_teleport and lat is not None and lon is not None:
        la, lo_ = out[lat_key], out[lon_key]
        ok = np.isfinite(la) & np.isfinite(lo_)
        if ok.sum() > 2:
            mlat = np.median(la[ok])
            dy = np.diff(la) * 111320.0
            dx = np.diff(lo_) * 111320.0 * np.cos(np.radians(mlat))
            step = np.hypot(dx, dy)
            # 200 kn ~ 103 m/s; at 40 Hz that is 2.6 m per sample. Allow a
            # generous multiple so normal driving is never touched.
            limit = settings.max_speed_kn * 0.514444 * 0.5
            with np.errstate(invalid="ignore"):
                jump = np.isfinite(step) & (step > max(limit, 10.0))
            bad = np.zeros(n, bool)
            bad[1:] = jump
            reject(bad, "GPS teleport", gps_keys)

    # 3b. A half-fix is not a fix. If one coordinate was rejected above and the
    #     other survived, the sample still looks usable to anything that checks
    #     only one of them - and the paired tests above (distance, teleport)
    #     cannot fire because they need both. Observed in this log: the spliced
    #     sentences gave longitude +10445 (rejected by range) while latitude 24
    #     remained finite and slipped through every later test.
    if lat is not None and lon is not None:
        half = np.isfinite(out[lat_key]) != np.isfinite(out[lon_key])
        reject(half, "incomplete fix (one coordinate only)", gps_keys)

    # 4. Optional per-channel spike removal for everything else.
    if settings.hampel:
        for key, v in list(out.items()):
            if key in ("uptime", "gpsTime", "imuSampleUtc") or key in generic:
                continue        # monotonic clocks, not signals
            bad = hampel_mask(v, settings.hampel_window, settings.hampel_sigmas)
            reject(bad, "spike (Hampel)", [key])

    # 5. Optional zero-phase smoothing. Runs LAST, on already-cleaned data:
    #    smoothing before outlier rejection would smear every spike across its
    #    neighbours instead of removing it.
    if settings.lowpass:
        fs = sample_rate(out)
        skip = {"uptime", "gpsTime", "imuSampleUtc", "fixQual", "numSats"}
        skip |= generic
        if not settings.lowpass_gps:
            skip |= {lat_key, lon_key}
        done = 0
        for key in list(out):
            if key in skip:
                continue
            out[key] = lowpass_zero_phase(out[key], fs, settings.lowpass_hz,
                                          settings.lowpass_passes)
            done += 1
        if done:
            report["low-pass %.1f Hz x%d (channels)"
                   % (settings.lowpass_hz, settings.lowpass_passes)] = done

    return out, report


# Fused channels that must never be smoothed component-wise. The quaternion is
# a unit-norm 4-vector: filtering its parts independently pushes it off the unit
# sphere, and every attitude angle derived from it is already available as its
# own channel, so there is nothing to gain either.
FUSED_NEVER = ("fused_qw", "fused_qx", "fused_qy", "fused_qz")
# Angles that wrap at 360. Smoothing these raw turns one 359 -> 1 step into a
# ramp back through 180, which puts the car briefly facing the wrong way.
FUSED_WRAPPED = ("fused_heading", "fused_yaw", "phoneCourse", "phoneHeading")
# The fused position triad. These are the estimator's equivalent of lat/lon, so
# they follow the same opt-in as lat/lon: smoothing them moves where the car was
# and therefore moves lap and sector times.
FUSED_POSITION = ("fused_posE", "fused_posN", "fused_posU",
                  "phoneLat", "phoneLon", "phoneAlt")


def lowpass_wrapped_deg(v, fs, cutoff_hz, passes=1):
    """Low-pass an angle in degrees, through the 360 wrap.

    Unwrap, filter, re-wrap. Unwrapping needs contiguous finite samples, so the
    gaps are bridged first - `np.unwrap` propagates a NaN forward over the whole
    remainder of the series, which silently voided every sample after the first
    dropout the one time it was done without this.
    """
    v = np.asarray(v, float)
    finite = np.isfinite(v)
    if finite.sum() < 3:
        return v.copy()
    idx = np.arange(len(v))
    bridged = np.interp(idx, idx[finite], v[finite])
    sm = lowpass_zero_phase(np.degrees(np.unwrap(np.radians(bridged))),
                            fs, cutoff_hz, passes)
    out = np.mod(sm, 360.0)
    out[~finite] = np.nan
    return out


def lowpass_fused(fused, settings, fs=None, data=None):
    """Apply ONLY the low-pass stage to estimator output channels.

    Fused channels deliberately skip the outlier stages - the estimator has
    already gated its own measurements, and re-rejecting its smooth output would
    punch holes in it. The LOW-PASS is a different thing: it is a display
    choice, and a fused trace sitting next to a smoothed raw one at a different
    bandwidth is exactly the kind of mismatch that reads as a broken estimator.
    So it is applied here, honouring the same cutoff, passes and GPS opt-in.

    Returns (new dict, channels smoothed); `fused` is not modified.
    """
    out = dict(fused)
    if not getattr(settings, "lowpass", False):
        return out, 0
    if fs is None:
        fs = sample_rate(data if data is not None else {})
    skip = set(FUSED_NEVER)
    if not getattr(settings, "lowpass_gps", False):
        skip |= set(FUSED_POSITION)
    n = 0
    for key, v in list(out.items()):
        if key in skip:
            continue
        if key in FUSED_WRAPPED:
            out[key] = lowpass_wrapped_deg(v, fs, settings.lowpass_hz,
                                           settings.lowpass_passes)
        else:
            out[key] = lowpass_zero_phase(v, fs, settings.lowpass_hz,
                                          settings.lowpass_passes)
        n += 1
    return out, n
