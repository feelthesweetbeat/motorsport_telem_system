# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Startup orientation and bias calibration, and which way the car is moving.

The unit is remounted between sessions and the firmware cannot assume anything
about how it is sitting. `triad_boot.py` already works out the mounting triad
from a log; this module turns that into something a filter can be STARTED from
- a gravity direction, a gyro bias, an attitude, and the one fact that cannot
be read off a stationary car: which way it drives away.

It does NOT produce an accelerometer bias, because a parked car cannot show
one. See `calibrate` for why the obvious calculation returns a guaranteed zero.

WHY THE DIRECTION MATTERS, AND ONLY HERE

Doppler speed is unsigned and GPS course is the direction of TRAVEL, not the
direction the car points. Those are the same thing while driving forward and
180 degrees apart in reverse. Every later stage is indifferent to the
difference, because the filter carries velocity in ENU and corrects attitude
against specific force; it is the INITIAL yaw that cares, and only that.

Getting it wrong costs the whole session: a filter started 180 degrees out in
yaw puts the accelerometer's forward axis against the direction of travel, so
every braking event reads as acceleration, and the attitude has to be dragged
round half a turn before anything agrees.

TLM019 is exactly that case. The car reversed out of its spot for 11.6 s and
about 3 m before driving off, and the GPS course flipped 185 degrees in one
second at 3.5 mph while the gyro saw 5.4 degrees of actual turn. A boot
calibration that starts in the stationary window - which is the point of
starting there - would otherwise start in reverse.

HOW THE DIRECTION IS DECIDED

Not by the acceleration vote, and not from the GPS course channel. Both fail at
the speeds reverse actually happens at:

* the **acceleration vote** (the residual `triad_boot.forward_from_motion`
  reports) is drift-free and local, but a 1.5 mph creep carries about 0.2
  m/s^2 of signal against a 2 m/s^2 residual. It is authoritative on track and
  decides nothing in a paddock, so it is used only to pick the anchor segment
  and confirm its sign;
* the **course channel** is noise below about 2 mph. The first draft of this
  compared it against the gyro and dropped every sample of TLM019's reverse,
  leaving the segment to inherit its neighbour's answer.

What does work is the DISPLACEMENT: 2.3 m of travel over 3 s is easy to
measure with a 0.19 m fix. Comparing that bearing against the gyro-propagated
heading collapses the problem to one constant,

    nose(t) = psi(t) + K

with K calibrated on the stretch carrying the most acceleration signal, where
the sign is not in doubt. On TLM019 the forward branch sits at K = -45.4 deg;
forward segments land 2-16 degrees off it and reverse segments 156-169, so the
two populations do not come close to touching.

`psi` is trustworthy because the gyro bias is re-measured at every stop (see
`gyro_bias_track`) - held constant it drifts 0.23 deg/s over 47 minutes.

A car can only change between forward and reverse while STATIONARY, so the
decision is made once per motion segment rather than per sample, which is both
physically right and a large gain in signal.
"""

import numpy as np

import triad_boot as tb

G0 = 9.80665

# Measured per-axis sensitivity, the same constants the firmware compiles in
# (FUSE_ACCEL_*) and units.py reports with. fusion.py's 8192.0 is the datasheet
# nominal for +-4 g and is 0.8% out on this unit.
ACCEL_COUNTS_PER_G = np.array([8257.3, 8236.0, 8238.3])
GYRO_COUNTS_PER_DPS = 65.5

MPH_TO_MS = 0.44704
DEG = np.pi / 180.0


# ---------------------------------------------------------------- stationary
def stationary_mask(t, speed_ms, accel_counts, valid=None,
                    speed_tol=0.1, accel_sd=120.0, win=41):
    """Samples where the car is demonstrably not moving.

    Zero Doppler alone is not enough. A torn I2C read or a door slam shows up
    as a large accelerometer excursion while the Doppler still reads zero, and
    averaging one of those into a bias estimate poisons it. So the specific
    force must also be STEADY over a window - not of any particular magnitude,
    which would re-assume the mounting this module exists to measure.
    """
    t = np.asarray(t, float)
    v = np.asarray(speed_ms, float)
    a = np.asarray(accel_counts, float)
    mag = np.linalg.norm(a, axis=1)
    k = int(win) | 1
    ker = np.ones(k) / k
    mu = np.convolve(np.nan_to_num(mag), ker, "same")
    var = np.convolve(np.nan_to_num(mag) ** 2, ker, "same") - mu ** 2
    sd = np.sqrt(np.maximum(var, 0.0))
    m = np.isfinite(v) & (v <= speed_tol) & np.isfinite(mag) & (sd < accel_sd)
    if valid is not None:
        m &= np.asarray(valid, bool)
    return m


def runs_of(mask, t, min_s=1.0):
    """Contiguous [start, end] index pairs where `mask` holds for `min_s`."""
    mask = np.asarray(mask, bool)
    if not mask.any():
        return []
    d = np.diff(mask.astype(int))
    out = []
    start = 0 if mask[0] else None
    for e in np.flatnonzero(d):
        if d[e] < 0:
            if start is not None:
                out.append((start, int(e)))
            start = None
        else:
            start = int(e) + 1
    if start is not None:
        out.append((start, len(mask) - 1))
    return [(a, b) for a, b in out if t[b] - t[a] >= min_s]


def gyro_bias_track(t, gyro_counts, still, min_s=8.0):
    """Gyro bias per sample, re-measured at every stop and interpolated.

    MEMS bias is mostly temperature, and on TLM019 it walks steadily as the
    unit warms: the yaw-axis bias measured at each of 16 stops goes from
    +1.365 deg/s at boot to +1.133 deg/s 47 minutes later. A single boot
    measurement is therefore right at boot and 0.23 deg/s wrong by the end,
    which is 14 degrees of yaw per minute of open-loop integration.

    The filter has a bias STATE for this and should track it. This track is for
    the things that run before the filter - above all the yaw propagation that
    decides forward from reverse across a gap, which must not be asked to
    absorb a drifting bias over a 171 s stop.

    Held flat outside the first and last stop rather than extrapolated: a
    straight line fitted to thermal drift and run past its data is a good way
    to invent a bias that was never there.
    """
    t = np.asarray(t, float)
    g = np.asarray(gyro_counts, float)
    runs = runs_of(still, t, min_s)
    if not runs:
        return np.zeros_like(g), []
    tc, bc = [], []
    for a, b in runs:
        seg = g[a:b + 1]
        ok = np.isfinite(seg).all(axis=1)
        if ok.sum() < 20:
            continue
        tc.append(0.5 * (t[a] + t[b]))
        bc.append(np.median(seg[ok], axis=0))
    if not tc:
        return np.zeros_like(g), []
    tc = np.asarray(tc, float)
    bc = np.asarray(bc, float)
    out = np.empty_like(g)
    for j in range(3):
        out[:, j] = np.interp(t, tc, bc[:, j])
    return out, list(zip(tc.tolist(), bc.tolist()))


# ---------------------------------------------------------- motion direction
def _wrap180(x):
    return (np.asarray(x, float) + 180.0) % 360.0 - 180.0


def heading_track(t, gyro_rads, up):
    """Car heading from the gyro, relative, in degrees.

    Course is clockwise from North and `om_up` is counter-clockwise about up,
    so heading DECREASES as om_up rises. With the bias re-measured at every
    stop this tracks the GPS to about +-12 degrees over 47 minutes, which is
    what makes everything below work.
    """
    om = np.asarray(gyro_rads, float) @ up
    step = 0.5 * (om[1:] + om[:-1]) * np.diff(np.asarray(t, float))
    return -np.degrees(np.concatenate([[0.0], np.cumsum(np.nan_to_num(step))]))


def travel_bearing(t, east, north, win_s=1.5, min_move_m=0.5):
    """Direction the car actually moved, from the fixes, at any speed.

    From DISPLACEMENT rather than the GPS course channel, because the course
    channel is noise below about 2 mph and reverse happens below that. Returns
    (bearing_deg, moved_m); bearing is NaN where the car did not move far
    enough over the window for the direction to mean anything.
    """
    t = np.asarray(t, float)
    e = np.asarray(east, float)
    n = np.asarray(north, float)
    k = max(1, int(round(win_s / max(np.median(np.diff(t)), 1e-6))))
    idx = np.arange(len(t))
    lo = np.clip(idx - k, 0, len(t) - 1)
    hi = np.clip(idx + k, 0, len(t) - 1)
    de, dn = e[hi] - e[lo], n[hi] - n[lo]
    moved = np.hypot(de, dn)
    brg = np.full(len(t), np.nan)
    ok = np.isfinite(moved) & (moved > min_move_m)
    brg[ok] = np.degrees(np.arctan2(de[ok], dn[ok])) % 360.0
    return brg, moved


def travel_direction(t, accel_ms2, gyro_rads, speed_ms, east, north, valid,
                     up, fwd, left, move_ms=0.35, min_s=1.0):
    """Per-sample +1 forward / -1 reverse, decided once per motion segment.

    The model is one constant: the car's nose points along `psi(t) + K`, and
    the car travels along that bearing going forwards or 180 degrees from it
    going backwards. `K` is calibrated on the stretch with the most
    acceleration signal - the on-track driving, where the sign is not in doubt -
    and everything else is then classified by which branch it falls on.

    Decided per motion SEGMENT rather than per sample because a car can only
    change between forward and reverse while stationary. That is both the
    physics and a large gain in signal: the reverse creep carries about 0.2
    m/s^2 of acceleration, far under the noise, but 2.3 m of displacement.

    Returns (sign, segments, info).
    """
    t = np.asarray(t, float)
    v = np.asarray(speed_ms, float)
    valid = np.asarray(valid, bool)
    psi = heading_track(t, gyro_rads, up)
    brg, moved = travel_bearing(t, np.where(valid, east, np.nan),
                                np.where(valid, north, np.nan))
    delta = _wrap180(brg - psi)

    # The acceleration vote, used ONLY to pick the anchor and confirm its sign.
    om_up = np.asarray(gyro_rads, float) @ up
    a_in = np.asarray(accel_ms2, float) - up * G0
    along, alat = a_in @ fwd, a_in @ left
    k = max(3, int(round(0.5 / max(np.median(np.diff(t)), 1e-6))) | 1)
    dv = np.gradient(np.convolve(np.nan_to_num(v), np.ones(k) / k, "same"), t)

    moving = np.isfinite(v) & (v > move_ms)
    segs = []
    for i0, i1 in runs_of(moving, t, min_s):
        sl = slice(i0, i1 + 1)
        z = dv[sl] + 1j * (v * om_up)[sl]
        w = along[sl] + 1j * alat[sl]
        ok = np.isfinite(z) & np.isfinite(w)
        gain = wgt = 0.0
        if ok.sum() >= 10:
            wgt = float(np.sum(np.abs(z[ok]) ** 2))
            gain = float(np.sum(np.real(np.conj(z[ok]) * w[ok]))) / max(wgt, 1e-9)
        segs.append(dict(i0=i0, i1=i1, t0=float(t[i0]), t1=float(t[i1]),
                         vmax=float(np.nanmax(v[sl])), gain=gain, weight=wgt,
                         n_bearing=int(np.isfinite(delta[sl]).sum()),
                         sign=0, how="", offset=np.nan))
    if not segs:
        return np.ones(len(t)), segs, dict(K=np.nan, psi=psi, delta=delta)

    anchor = int(np.argmax([s["weight"] for s in segs]))
    asl = slice(segs[anchor]["i0"], segs[anchor]["i1"] + 1)
    da = delta[asl][np.isfinite(delta[asl])]
    if da.size < 50:
        raise ValueError("the anchor segment has only %d usable bearings"
                         % da.size)
    K = float(np.degrees(np.arctan2(np.sin(np.radians(da)).mean(),
                                    np.cos(np.radians(da)).mean())))
    if segs[anchor]["gain"] < 0:
        # The acceleration says the anchor itself is reverse: flip the branch
        # rather than silently calling the whole session backwards.
        K = _wrap180(K + 180.0)
        segs[anchor]["how"] = "anchor, acceleration says REVERSE"

    for s in segs:
        sl = slice(s["i0"], s["i1"] + 1)
        dd = delta[sl][np.isfinite(delta[sl])]
        if dd.size < 3:
            s["sign"] = 0
            s["how"] = "moved too little to show a direction"
            continue
        off = np.abs(_wrap180(dd - K))
        s["offset"] = float(np.median(off))
        s["sign"] = -1 if s["offset"] > 90.0 else 1
        s["how"] = ("%d bearings, median %.0f deg from the forward branch"
                    % (dd.size, s["offset"]))
    # Segments that showed no direction of their own take the previous answer.
    last = 1
    for s in segs:
        if s["sign"] == 0:
            s["sign"] = last
            s["how"] += " - inherited"
        last = s["sign"]

    sign = np.ones(len(t))
    for s in segs:
        sign[s["i0"]:s["i1"] + 1] = s["sign"]
    return sign, segs, dict(K=K, psi=psi, delta=delta, anchor=anchor)


# ---------------------------------------------------------------- the result
class BootCal(object):
    """What a car can know about itself before it has driven anywhere."""

    def __init__(self):
        self.up = np.array([0.0, 0.0, 1.0])      # gravity direction, IMU axes
        self.fwd = np.array([1.0, 0.0, 0.0])     # mounting triad, IMU axes
        self.left = np.array([0.0, 1.0, 0.0])
        self.gyro_bias = np.zeros(3)             # counts
        self.gyro_bias_track = None              # (n,3) counts, per sample
        self.g_meas = G0
        self.g_error = 0.0                       # fraction, vs standard g
        self.still = None                        # bool mask
        self.boot_still = None                   # the FIRST stationary run
        self.init_i = None                       # where to start the filter
        self.init_yaw = None                     # rad, ccw from East
        self.first_move_i = None
        self.first_move_reverse = False
        self.sign = None                         # +1/-1 per sample
        self.segments = []
        self.K = None                            # forward branch, deg
        self.psi = None                          # gyro heading track, deg
        self.triad = None
        self.origin = None
        self.notes = []

    def __repr__(self):
        return ("<BootCal up=%s fwd=%s g=%.4f first_move=%s>"
                % (np.round(self.up, 4), np.round(self.fwd, 4), self.g_meas,
                   "REVERSE" if self.first_move_reverse else "forward"))


def calibrate(t, accel_counts, gyro_counts, speed_mph, lat, lon,
              valid, accel_counts_per_g=None,
              gyro_counts_per_dps=GYRO_COUNTS_PER_DPS, boot_still_s=5.0,
              origin=None):
    """The whole startup sequence, from raw counts and raw fixes.

    Order matters, and it is the order the car can actually do it in:

      1. find the stationary window at boot;
      2. gyro bias and the gravity direction from it - UP is exact here and
         nowhere else, because specific force at rest IS minus gravity;
      3. the mounting triad from the driving that follows, which is the only
         thing that reveals which way the box faces;
      4. which way the car went, per motion segment;
      5. the attitude to start the filter from.

    Steps 3 and 4 need the future, which is why this is a PC-side pass. The
    firmware equivalent runs 1 and 2 at boot and finishes 3 and 4 over the
    first lap - the same quantities, measured later.
    """
    import fusion_full as ff

    t = np.asarray(t, float)
    acc_c = np.asarray(accel_counts, float)
    gyr_c = np.asarray(gyro_counts, float)
    v = np.asarray(speed_mph, float) * MPH_TO_MS
    lat = np.asarray(lat, float)
    lon = np.asarray(lon, float)
    # The same screen the filter applies. The firmware emits 2400.0000N /
    # 12100.0000E before first lock, and those parse as a perfectly good fix
    # off the coast of Taiwan - which put the boot window 27 s before the
    # receiver had actually locked.
    valid = ff.plausible_fix(lat, lon, np.asarray(valid, bool))
    cpg = np.asarray(accel_counts_per_g if accel_counts_per_g is not None
                     else ACCEL_COUNTS_PER_G, float)

    cal = BootCal()
    cal.still = stationary_mask(t, v, acc_c)

    # ---- 1/2. the boot window, and what it measures -----------------------
    # A GPS fix is required somewhere IN the window: without one there is no
    # Doppler, so "stationary" would be asserted rather than observed. In the
    # window and not at every sample, because `valid` carries a Hampel outlier
    # mask that rejects a few percent scattered throughout - ask for contiguity
    # in that and no window of any length exists. The estimates below are
    # medians, which is the right answer to scattered outliers anyway.
    boot_runs = [r for r in runs_of(cal.still, t, boot_still_s)
                 if valid[r[0]:r[1] + 1].sum() >= 20]
    if not boot_runs:
        raise ValueError("no stationary window of %.1f s with a GPS fix - "
                         "cannot calibrate orientation at boot" % boot_still_s)
    a0, b0 = boot_runs[0]
    cal.boot_still = (a0, b0)
    bs = slice(a0, b0 + 1)
    cal.gyro_bias = np.median(gyr_c[bs], axis=0)
    acc_si = acc_c / cpg * G0
    cal.up, cal.g_meas = tb.up_from_still(acc_si[bs])
    # A stationary accelerometer reads one g. If it does not, `accel_counts_per_g`
    # is wrong for this log and EVERY number below it is built on sand - the
    # gravity direction still normalises to a unit vector, so nothing downstream
    # looks wrong, it is just wrong. TLM004 was logged at a different full-scale
    # range (4432 counts/g against TLM019's 8066) and came out as a confident
    # |g| of 5.291 m/s^2 and a 20 degree mount tilt, neither of which is real.
    # fusion.calibrate_static has always bounded this; so does this now.
    if not (0.85 * G0 < cal.g_meas < 1.15 * G0):
        raise ValueError(
            "stationary |a| is %.3f m/s^2, %.0f%% from gravity - "
            "accel_counts_per_g (%s) is wrong for this log, probably a "
            "different full-scale range" % (cal.g_meas,
                                            100.0 * abs(cal.g_meas / G0 - 1.0),
                                            np.round(cpg, 1)))
    cal.notes.append("boot window %.1f-%.1f s (%.1f s, %d samples)"
                     % (t[a0], t[b0], t[b0] - t[a0], b0 - a0 + 1))

    # NO accelerometer bias is extracted here, and the reason is worth stating
    # because the obvious calculation returns a guaranteed zero. A stationary
    # accelerometer measures -g plus its bias, and `up` is that whole vector
    # normalised - so the bias component PERPENDICULAR to `up` is, by
    # construction, exactly zero in the frame `up` just defined. It has been
    # absorbed into the direction, as a tilt.
    #
    # That is not a loss. The filter's attitude is initialised from the same
    # `up`, so tilt and bias start mutually consistent and the stationary car
    # is predicted correctly; driving then separates them, because a bias is
    # fixed in the body while gravity is not.
    #
    # What a stationary car DOES show is the magnitude error, which is a bias
    # along gravity and a scale error summed - also inseparable at rest, and
    # left to the filter's b_a and s_a states.
    cal.g_error = cal.g_meas / G0 - 1.0
    if abs(cal.g_error) > 0.01:
        cal.notes.append(
            "stationary |a| is %.4f m/s^2, %.2f%% from standard gravity - "
            "accelerometer scale or a bias along gravity, which a parked car "
            "cannot tell apart" % (cal.g_meas, 100.0 * cal.g_error))

    cal.gyro_bias_track, stops = gyro_bias_track(t, gyr_c, cal.still)
    cal.notes.append("gyro bias re-measured at %d stops" % len(stops))

    # ---- 3. the mounting triad from the driving --------------------------
    gyr_si = (gyr_c - cal.gyro_bias_track) / gyro_counts_per_dps * DEG
    try:
        jt = tb.joint_triad(acc_si, gyr_si, v, t, cal.up, g_meas=cal.g_meas)
    except ValueError as exc:
        raise ValueError("mounting triad: %s" % exc)
    cal.fwd, cal.left = jt["fwd"], jt["left"]
    cal.triad = jt
    cal.notes.append("triad from driving: up moved %.2f deg from parked "
                     "gravity, residual %.2f m/s^2, n=%d"
                     % (np.degrees(np.arccos(np.clip(
                         abs(jt["up"] @ cal.up), -1, 1))),
                        jt["resid_ms2"], jt["n"]))

    # ---- 4. which way the car went ---------------------------------------
    if origin is None:
        origin = ff.choose_origin(lat, lon, valid)
    east, north = ff.ll_to_enu(lat, lon, origin[0], origin[1])
    cal.origin = origin
    cal.sign, cal.segments, info = travel_direction(
        t, acc_si, gyr_si, v, east, north, valid, cal.up, cal.fwd, cal.left)
    cal.K = info["K"]
    cal.psi = info["psi"]
    n_rev = sum(1 for sg in cal.segments if sg["sign"] < 0)
    cal.notes.append("forward branch at %+.1f deg; %d of %d motion segments "
                     "are reverse" % (cal.K, n_rev, len(cal.segments)))

    # ---- 5. where and how to start ---------------------------------------
    # Start INSIDE the boot window, not at the first motion: velocity is known
    # to be zero there and position is a straight GPS read, so only yaw has to
    # come from elsewhere - and `psi + K` supplies it, carried back from the
    # driving by the gyro. That is exactly the look-ahead a post-processing
    # pass is for, and it is why this does not need the first motion to be fast
    # enough for the course channel to work.
    cal.init_i = a0
    nose = cal.psi[a0] + cal.K
    cal.init_yaw = np.radians(90.0 - nose)
    first = next((sg for sg in cal.segments if sg["i0"] > b0), None)
    if first is not None:
        cal.first_move_i = first["i0"]
        cal.first_move_reverse = first["sign"] < 0
        cal.notes.append(
            "first motion at %.1f s, %.1f mph, %s (%s)"
            % (t[first["i0"]], first["vmax"] / MPH_TO_MS,
               "REVERSE" if first["sign"] < 0 else "forward", first["how"]))
    cal.notes.append("start at %.1f s with the nose at %.1f deg (yaw %.1f "
                     "ccw from East)"
                     % (t[a0], nose % 360.0, np.degrees(cal.init_yaw) % 360.0))
    return cal


def init_quaternion(cal):
    """Body(IMU)->ENU attitude to start from: gravity for level, course for yaw.

    Roll and pitch come from the measured gravity direction, which is exact at
    rest - and NOT from the mounting triad's `up`, because those differ by the
    slope of the parking spot and the car really is pitched by that slope.
    Yaw is the one angle gravity cannot see, and it comes from where the car
    went next, with the reverse correction already applied.
    """
    u_b = np.asarray(cal.up, float)
    u_b = u_b / np.linalg.norm(u_b)
    f_b = np.asarray(cal.fwd, float)
    f_b = f_b - u_b * (u_b @ f_b)
    f_b /= np.linalg.norm(f_b)
    l_b = np.cross(u_b, f_b)

    c = np.pi / 2.0 - cal.init_yaw          # back to course, cw from North
    f_e = np.array([np.sin(c), np.cos(c), 0.0])
    u_e = np.array([0.0, 0.0, 1.0])
    l_e = np.cross(u_e, f_e)
    # R maps body axes to ENU: columns of [f_e l_e u_e] against [f_b l_b u_b].
    return np.c_[f_e, l_e, u_e] @ np.c_[f_b, l_b, u_b].T
