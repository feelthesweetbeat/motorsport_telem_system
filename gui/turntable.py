# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Turntable calibration: the full gyro 3x3, plus the accelerometer cross terms.

A record deck spins at an exactly known rate, which makes it a rate table. That
is what makes it worth the afternoon: the gyro matrix is the one calibration in
this project that cannot be obtained any other way.

  * **Gyro scale.** Estimated from driving it is badly mask-sensitive - the same
    log has produced 1.70, 3.53 and 5.35 counts/(deg/s) depending on which
    samples were included, because any speed gate discards the slow corners
    where all the turning is. On a turntable the truth is known, so there is
    nothing to estimate against and nothing to get wrong.
  * **Gyro cross-axis terms.** Not observable from driving AT ALL. A car turns
    about one axis, the vertical one, so the other two columns of M_g are never
    excited and no amount of lap data will constrain them. Here you simply point
    a different axis at the ceiling.
  * **Accelerometer cross-axis terms.** Per-axis accelerometer scale and bias
    are already measured and compiled in - 8257.3 / 8236.0 / 8238.3 counts/g,
    from six hand-held faces; see `accel_cal.py` and estimator.md 7.3. What
    those six UNKNOWN attitudes could not do is separate a tilted box from a
    cross-coupled sensor: the off-axis residual reached 0.055 g and could have
    been either. Here the rotation axis is measured from the data, so the two
    separate.

Exact rates, since the platter speeds are defined:

    33 1/3 RPM = 200.000 deg/s = 3.490659 rad/s = 13100 counts at 65.5
    45     RPM = 270.000 deg/s = 4.712389 rad/s = 17685 counts
    78     RPM = 468.000 deg/s = 8.168141 rad/s = 30654 counts

All three fit inside the configured +-500 deg/s, 78 RPM with 6.9% of the int16
range to spare, so every platter speed on the deck is usable.

THE TRICK THAT MAKES IT EASY

The platter's rotation axis is vertical. So is gravity. So the accelerometer
reading in each orientation gives the unit vector of the rotation axis in body
axes, and the mounting angles never have to be measured:

    omega_true = Omega * u_hat,    u_hat from the accelerometer

With that, the gyro model `g_meas = M_g @ omega_true + b_g` becomes an ordinary
linear least-squares problem for all twelve parameters of M_g and b_g, from four
or more orientations with non-coplanar axes. M_g carries scale AND cross-axis
misalignment, neither of which is observable from driving.

WHAT THE LOG CONTAINS, AND WHY THAT MAKES THIS SAFE TO REPEAT

`gyroX/Y/Z` and `accelX/Y/Z` in the CSV are RAW REGISTER COUNTS, read straight
out of the IMU at 200 Hz and decimated to the 40 Hz record rate. Nothing on the
car touches them: not M_g, not b_g, not the boot still-window bias, not whatever
happens to be in CAL.TXT. So a turntable log is valid whatever state the car's
calibration is in, and a bad calibration cannot poison the fit meant to replace
it. The FUSED channels in the same file are corrected and must not be used here.

THE TRICK HAS ONE TRAP, AND IT IS EXPENSIVE

The accelerometer does not only see gravity while the platter turns. omega and r
are both fixed in the body, so the centripetal term `-Omega^2 r_perp` is fixed
in the body too and does not average out over a revolution. It sits
perpendicular to the rotation axis and tilts the measured direction by
`atan(Omega^2 r / g)` - **10.56 degrees at 0.15 m and 33 1/3 RPM**, which is the
radius this very protocol tells you to use. Left in, it put the gyro scale 19.6%
out and invented 11-13 degrees of cross-axis tilt. Taking the axis from the STATIC
reading instead recovers the scale to 0.007% on the same data, because nothing
is spinning at rest - that is the fix, and `axis_from_static` is it.

There is no projection that rescues the spinning mean: subtracting "the
perpendicular part of (spin - static)" is algebraically the static answer again.
With one platter speed on a tilted platter the axis cannot be known better than
the tilt. `axis_from_rate_sweep` beats that when the ramp spans two or more
revolutions, and `axis_from_two_speeds` is exact.

WHAT SETS THE ACCURACY FLOOR

  * **Platter speed, and it dominates everything else.** Quartz direct drive is
    ~0.01%, belt drive 0.5-1%. Averaging the gyro over a 30 s hold at 40 Hz
    already gets the mean rate to 0.078 counts, which is 0.0006% of 200 deg/s -
    four orders of magnitude better than a belt drive's speed error. So do not
    spend the afternoon on long holds; spend five minutes timing the platter.
    Time 100 revolutions: 180.0 s at 33 1/3, 133.3 s at 45, 76.9 s at 78. A
    stopwatch good to half a second over that pins the speed to 0.3%.
  * Platter level, which costs the axis exactly the tilt angle - measured, a 2
    degree tilt puts the static axis 2.00 degrees out, and
    `check_platter_level()` reads the tilt back to 2.00.
    A degree is tolerable; it lands in the gyro cross-axis terms, which are only
    a few degrees themselves. `axis_from_two_speeds()` removes it entirely
    (0.01 degrees on the same tilted synthetic), so record at least some
    orientations at two platter speeds if the deck will not sit flat.
  * Rate stability across a hold - `check_rate_stability()`. A constant spin is
    constant by construction, so a drifting reading is the measurement lying.
  * The measured radius, for the lever arm only, which is a cross-check here and
    not an input to anything.
"""

import math

import numpy as np

RPM_33 = 100.0 / 3.0            # 33 1/3 exactly
RPM_45 = 45.0
RPM_78 = 78.0

# WHICH WAY DOES OMEGA POINT? The accelerometer gives the UP direction u, but
# the rotation SENSE relative to u is not in the data - it is a fact about
# record decks, and getting it wrong negates the entire matrix.
#
# A platter turns CLOCKWISE seen from above, so by the right-hand rule omega
# points DOWN: omega_true = -Omega * u. Assuming +u instead comes back as a
# cleanly NEGATIVE diagonal in M_g, which is the symptom to watch for, and
# M_g_inv then flips the sign of every rate the firmware computes.
#
# Confirmed independently on TLM001_testbed_round2: compass heading rate is
# positive for a clockwise turn, and regressing gyro.up against it gives a
# slope of -1767 counts/(rad/s) - negative, so gyro.up is negative when the car
# turns clockwise, which is omega along -up. (That log brackets the MAGNITUDE
# only to 30.9-71.7 counts/deg/s because GPS heading rate is noisy and
# errors-in-variables attenuates the slope; it contains 65.5 and is 2x too wide
# to be useful, which is the whole argument for a turntable. The SIGN is immune
# to that attenuation.)
PLATTER_SENSE = -1.0

G0 = 9.80665


def rpm_to_dps(rpm):
    """Platter speed to degrees per second. 33 1/3 RPM is exactly 200 deg/s."""
    return rpm * 6.0


def rpm_to_rads(rpm):
    return math.radians(rpm_to_dps(rpm))


class Orientation:
    """One mounting angle: a static segment and a spinning segment.

    `accel_static` / `gyro_static` are the means over a still segment, in raw
    counts. `accel_spin` / `gyro_spin` are the means over a constant-speed
    segment at `rpm`. `radius_m` is the distance from the spindle to the IMU,
    measured with a ruler, and is optional - it is only used to sanity-check the
    fitted lever arm, never to produce it.
    """

    def __init__(self, name, accel_static, gyro_static, accel_spin, gyro_spin,
                 rpm=RPM_33, radius_m=None, axis_override=None):
        self.name = name
        # Set this from `axis_from_rate_sweep()` (needs a ramp of two or more
        # revolutions) or, best, `axis_from_two_speeds()` (exact). Left None,
        # the axis comes from the STATIC reading, whose error is the platter
        # tilt. NEVER the spinning mean: the Omega^2 r term is constant in body
        # axes, does not average out, and tilts it by atan(Omega^2 r / g) -
        # 10.56 degrees at 0.15 m and 33 1/3 RPM.
        self.axis_override = (None if axis_override is None
                              else np.asarray(axis_override, float))
        self.accel_static = np.asarray(accel_static, float)
        self.gyro_static = np.asarray(gyro_static, float)
        self.accel_spin = np.asarray(accel_spin, float)
        self.gyro_spin = np.asarray(gyro_spin, float)
        self.rpm = rpm
        self.radius_m = radius_m

    def axis(self, accel_cal=None):
        """Unit rotation axis in body axes, from the static accelerometer.

        The platter axis is vertical and so is gravity, so the direction the
        accelerometer reports at rest IS the rotation axis. This is why no
        mounting angle has to be measured or held to any tolerance.

        `accel_cal` is the result of `fit_accel`, and passing it MATTERS. An
        uncorrected accelerometer carries its bias into this direction: 63
        counts of bias on a 4421-count gravity vector tilts the axis by 0.8
        degrees, which then propagates straight into the gyro fit and left the
        recovered gyro bias 2.7 counts out against a measurement noise of 0.16.
        So the order is accelerometer first, then gyro - see `calibrate_all`.
        """
        if self.axis_override is not None:
            u = self.axis_override
            return u / np.linalg.norm(u)
        return self._axis_from_static(accel_cal)

    def omega(self, accel_cal=None):
        """True angular velocity vector in body axes, rad/s.

        The ONE place the platter's rotation sense is applied - see
        `PLATTER_SENSE`. Everything that needs omega_true goes through here so
        the sign cannot be got right in one fit and wrong in another.
        """
        return PLATTER_SENSE * rpm_to_rads(self.rpm) * self.axis(accel_cal)

    def _axis_from_static(self, accel_cal=None):
        """Delegates to the module function; see `axis_from_static`."""
        a = self.accel_static
        if accel_cal is not None:
            a = accel_cal["T_a"] @ (a - accel_cal["b_a"])
        n = np.linalg.norm(a)
        return a / n if n > 0 else np.array([0.0, 0.0, 1.0])


# ------------------------------------------------------------------ the traps
def check_rate_stability(t, gyro, axis_hint=None, min_span=20.0):
    """Does the reported rate drift across a sustained spin?

    Fits a straight line to the projected rate against time. The spin is
    constant by construction, so any slope is the measurement system lying: a
    platter sagging under load, a belt slipping as it warms, a thermal scale
    drift, or filtering with a pole slow enough to still be settling. Whatever
    the cause, a scale fitted across the segment references a moving number, so
    this runs before anything from that segment is believed.

    Returns (slope_per_s, fraction_lost_over_the_segment, verdict).
    """
    t = np.asarray(t, float)
    gyro = np.asarray(gyro, float)
    if len(t) < 50 or t[-1] - t[0] < min_span:
        return 0.0, 0.0, "segment too short to tell"
    u = (np.asarray(axis_hint, float) if axis_hint is not None
         else gyro.mean(axis=0) / max(np.linalg.norm(gyro.mean(axis=0)), 1e-9))
    proj = gyro @ u
    A = np.c_[t - t[0], np.ones(len(t))]
    slope, intercept = np.linalg.lstsq(A, proj, rcond=None)[0]
    span = t[-1] - t[0]
    frac = abs(slope * span / intercept) if abs(intercept) > 1e-9 else 0.0
    if frac > 0.05:
        verdict = ("FAIL - the rate drifted %.1f%% over %.0f s; the platter "
                   "speed or the sensor is not stable, so nothing fitted from "
                   "this segment means anything" % (100 * frac, span))
    elif frac > 0.01:
        verdict = "marginal - %.1f%% drift over %.0f s" % (100 * frac, span)
    else:
        verdict = "ok - %.2f%% drift over %.0f s" % (100 * frac, span)
    return float(slope), float(frac), verdict



def check_platter_level(t, accel, rpm, lsb_per_g=8243.9):
    """Measure platter tilt from the spin-frequency wobble in the accelerometer.

    On a LEVEL platter the body frame spins about the gravity vector, so gravity
    in body axes is CONSTANT through a revolution. Tilt the platter by beta and
    gravity traces a cone instead, appearing as a sinusoid at the spin frequency
    with amplitude g*sin(beta) - about 0.17 m/s^2, or 77 counts, for a single
    degree. So the tilt does not have to be eliminated by levelling, it can be
    measured and corrected.

    This matters because the rotation axis is taken from the STATIC
    accelerometer, i.e. from gravity. If the platter is tilted, gravity and the
    rotation axis differ by beta, and the gyro fit quietly absorbs beta as
    cross-axis misalignment - corrupting the very terms the test exists to
    measure.

    Returns (beta_deg, amplitude_counts, verdict).
    """
    t = np.asarray(t, float)
    a = np.asarray(accel, float)
    f = rpm / 60.0                      # revolutions per second
    span = t[-1] - t[0]
    if span < 2.0 / f:
        return 0.0, 0.0, "segment shorter than two revolutions; cannot tell"
    # Project out the mean, then fit sin/cos at the spin frequency on each axis.
    w = 2.0 * math.pi * f
    C, S = np.cos(w * t), np.sin(w * t)
    A = np.c_[C, S, np.ones(len(t))]
    amp2 = 0.0
    for k in range(3):
        c, sn, _ = np.linalg.lstsq(A, a[:, k], rcond=None)[0]
        amp2 += c * c + sn * sn
    # Divide by sqrt(2): the wobble is ONE rotating vector, and summing the
    # quadrature amplitudes c^2+s^2 over the axes it spans counts it twice.
    # Without this the tilt reads high by exactly 1.414 (0.25 deg came back as
    # 0.356, 2.5 as 3.54).
    amp = math.sqrt(amp2 / 2.0)         # counts, true vector wobble
    beta = math.degrees(math.asin(min(1.0, amp / lsb_per_g)))
    if beta > 1.0:
        verdict = ("platter tilted %.2f deg - correct for it or re-level; this "
                   "would enter the gyro fit as misalignment" % beta)
    elif beta > 0.25:
        verdict = "platter tilt %.2f deg - small, worth correcting" % beta
    else:
        verdict = "platter level to %.2f deg - negligible" % beta
    return beta, amp, verdict


def axis_from_static(accel_static, accel_cal=None):
    """Rotation axis in body axes, from the STATIC accelerometer reading.

    At rest the accelerometer sees gravity alone, and on a level platter gravity
    IS the rotation axis, so this is correct to the platter tilt and nothing
    else. That makes it the fallback estimator, and a perfectly good one when
    the deck sits flat.

    NEVER USE THE SPINNING MEAN FOR THIS. omega and r are both fixed in the
    body, so the centripetal term `-Omega^2 r_perp` is constant in body axes and
    survives any amount of averaging; it sits perpendicular to the axis and
    tilts the spin mean by `atan(Omega^2 r / g)`, which is **10.56 degrees at
    0.15 m and 33 1/3 RPM** - the radius the protocol asks for, because a large
    radius is what makes the lever arm observable. Measured against synthetic
    truth, using the raw spin mean put the gyro scale 19.6% out, the bias 28
    counts out, the cross-axis tilts at 11-13 degrees of fiction and the
    recovered radius at 0.0066 m instead of 0.150. It is invisible at r = 0,
    which is how it survived the original synthetic validation.

    AND THERE IS NO CLEVER PROJECTION THAT FIXES IT. An earlier version of this
    function subtracted "the perpendicular part of (spin - static)" from the
    spin mean, which looked like a centripetal correction and is algebraically
    a no-op:

        m - [d - u_s(u_s.d)] = s + u_s(u_s.d),   d = m - s

    which is parallel to `u_s` - i.e. it returns exactly this function's answer,
    having taken a longer route. With one platter speed and a tilted platter the
    axis genuinely cannot be known better than the tilt. The two ways out are
    real, not algebraic: `axis_from_rate_sweep` (needs a ramp spanning at least
    two revolutions) and `axis_from_two_speeds` (exact, needs two sustained
    speeds in one orientation).
    """
    s_ = np.asarray(accel_static, float)
    s_ = s_.mean(axis=0) if s_.ndim > 1 else s_
    if accel_cal is not None:
        s_ = accel_cal["T_a"] @ (s_ - accel_cal["b_a"])
    n = np.linalg.norm(s_)
    return s_ / n if n > 0 else np.array([0.0, 0.0, 1.0])


def axis_from_rate_sweep(accel, gyro, accel_cal=None, min_span=0.5):
    """Axis from a RAMP, by regressing the accelerometer against the rate squared.

    The best of the three estimators, and the one to use when the log contains
    the spin-up and spin-down - which a continuous recording always does.

    Through the ramp the accelerometer sees

        a = g_body  -  Omega^2 r_perp

    where `g_body` does not depend on speed and the centripetal term goes as
    Omega^2. So a straight line fitted to each accelerometer axis against the
    measured |gyro|^2 has an INTERCEPT that is gravity alone, which is the
    rotation axis, and a slope proportional to r_perp. This is
    `axis_from_two_speeds` taken to the continuum, and it inherits the first of
    its two virtues outright: it needs no static segment at all.

    It inherits the second only PARTLY. On a tilted platter it came out 0.58
    degrees off against a 2 degree tilt - better than the static estimator's
    2.01, but not the 0.012 that two speeds give. The reason is that at low rate
    the box barely turns, so the gravity cone does not average out and its
    sin(beta) component correlates with `x = |w|^2 ~ 0`, leaking into the
    intercept. Dropping the slowest part of the ramp reduces it at the cost of
    span.

    |gyro| is in raw counts, so the regressor is only proportional to Omega^2 -
    the unknown gyro scale is exactly what is being solved for. That does not
    matter: the INTERCEPT is scale-free, which is why only the axis comes out
    here and the radius is left to `lever_per_orientation`.

    Pass the ramp AND the hold together; the hold is what anchors the far end of
    the line. `min_span` is the fraction of the maximum rate squared that the
    sweep must cover, since a regression over a narrow range of x is just the
    mean with extra steps.

    Returns (u_hat, slope, span_fraction).
    """
    a = np.asarray(accel, float)
    g = np.asarray(gyro, float)
    if accel_cal is not None:
        a = (accel_cal["T_a"] @ (a - accel_cal["b_a"]).T).T
    x = (g * g).sum(axis=1)
    if len(x) < 50:
        raise ValueError("need >=50 samples for a rate sweep")
    span = (x.max() - x.min()) / max(x.max(), 1e-9)
    if span < min_span:
        raise ValueError("rate sweep covers only %.2f of the range; include "
                         "the ramp" % span)
    A = np.c_[x, np.ones(len(x))]
    sol, *_ = np.linalg.lstsq(A, a, rcond=None)
    slope, intercept = sol[0], sol[1]
    n = np.linalg.norm(intercept)
    if n <= 0:
        raise ValueError("degenerate rate sweep: zero intercept")
    return intercept / n, slope, float(span)


def axis_from_two_speeds(accel_mean_slow, rpm_slow, accel_mean_fast, rpm_fast,
                         accel_cal=None):
    """Axis AND perpendicular lever arm, exactly, from one orientation at two
    platter speeds.

    The spin mean splits into a gravity part that does not depend on speed and a
    centripetal part that goes as Omega^2:

        m = g cos(beta) u  -  Omega^2 r_perp

    Two speeds therefore separate them outright, with no reliance on the static
    reading and so no sensitivity to platter tilt at all:

        G = (W2^2 m1 - W1^2 m2) / (W2^2 - W1^2)      ->  u = G / |G|
        r_perp = (m1 - m2) / (W2^2 - W1^2)

    This is the gold standard for an orientation recorded at both 33 1/3 and 45
    (or better, 78) RPM, and it hands over r_perp as a free independent check on
    `fit_lever_arm`. Returns (u_hat, r_perp, g_cos_beta).
    """
    m1 = np.asarray(accel_mean_slow, float)
    m2 = np.asarray(accel_mean_fast, float)
    m1 = m1.mean(axis=0) if m1.ndim > 1 else m1
    m2 = m2.mean(axis=0) if m2.ndim > 1 else m2
    if accel_cal is not None:
        m1 = accel_cal["T_a"] @ (m1 - accel_cal["b_a"])
        m2 = accel_cal["T_a"] @ (m2 - accel_cal["b_a"])
    w1, w2 = rpm_to_rads(rpm_slow), rpm_to_rads(rpm_fast)
    d = w2 * w2 - w1 * w1
    if abs(d) < 1e-9:
        raise ValueError("the two speeds must actually differ")
    G = (w2 * w2 * m1 - w1 * w1 * m2) / d
    r_perp = (m1 - m2) / d
    n = np.linalg.norm(G)
    if n <= 0:
        raise ValueError("degenerate: the two spin means cancelled")
    return G / n, r_perp, float(n)


# -------------------------------------------------------------------- gyro fit
def fit_gyro(orientations, accel_cal=None, max_cond=1e4,
             extra_static_gyro=(), fix_bias=None):
    """Full gyro calibration: 3x3 scale/misalignment matrix and 3 biases.

    Model, in raw counts:

        gyro_meas = M_g @ omega_true + b_g

    with `omega_true = Omega * u_hat` known for every spinning segment and
    identically ZERO for every static one. Including the static segments is what
    pins the bias: with the spinning rows alone, bias trades off against the
    columns of M_g and came out 3-6 counts wrong on synthetic data where the
    static rows get it to a fraction of a count. The static readings measure
    bias directly, so there is no reason not to use them.

    Linear in all twelve unknowns, so one least-squares solve does it.

    `max_cond` guards the conditioning, which the rank alone does not. Four
    orientations can be full rank and still useless: on synthetic data a 4-point
    set passed the rank test and returned a scale error of 826 counts/(deg/s).
    Six - each face up and down - is comfortable, nine with obliques is better.

    `accel_cal` must be supplied - the rotation axis comes from the
    accelerometer, so an uncalibrated one tilts every axis by its bias angle.

    `extra_static_gyro` takes further (3,) still-segment gyro means from
    anywhere - other files, other attitudes, the far side of a flip. omega is
    identically zero in all of them, so every one measures b_g directly and the
    attitude is irrelevant; there is no reason to use only the one still run
    paired with each hold. On the six real logs this took 6 bias rows to 19.

    `fix_bias` HOLDS b_g at a given value and fits only M_g, and on real data
    that is the right thing to do. A still run measures the bias directly, with
    no model at all and about 1 count of scatter between runs. The spin rows
    measure it only through the model, so any systematic error in the rotation
    axis - a 0.577 degree platter tilt, on these logs - pushes them all the same
    way and least squares pays for it by moving the bias. Measured: b_g came out
    **12.7 counts** from the still-run mean on the Z axis, and the predicted
    pull from 18 spin rows against 57 static rows at a ~40-count systematic is
    9.6 counts, which is the same effect. Pass the still-run mean and let the
    spin rows determine the nine terms they actually constrain.

    Returns M_g, b_g, the inverse, per-axis scale in counts/(deg/s), the tilt of
    each column off its own axis, and the residual.
    """
    fixed = fix_bias is not None
    nb = 9 if fixed else 12
    bg_fixed = np.asarray(fix_bias, float) if fixed else np.zeros(3)
    rows = []
    rhs = []
    for o in orientations:
        pairs = [(o.omega(accel_cal), o.gyro_spin)]
        if not fixed:
            pairs.append((np.zeros(3), o.gyro_static))
        for w, meas in pairs:
            for k in range(3):
                row = np.zeros(nb)
                row[3 * k:3 * k + 3] = w
                if not fixed:
                    row[9 + k] = 1.0
                rows.append(row)
                rhs.append(meas[k] - bg_fixed[k] if fixed else meas[k])
    if not fixed:
        for meas in extra_static_gyro:
            meas = np.asarray(meas, float)
            for k in range(3):
                row = np.zeros(nb)
                row[9 + k] = 1.0        # omega is zero: a pure bias row
                rows.append(row)
                rhs.append(meas[k])
    A = np.asarray(rows)
    b = np.asarray(rhs)
    if A.shape[0] < nb or np.linalg.matrix_rank(A) < nb:
        raise ValueError(
            "need >=4 orientations with non-coplanar rotation axes; "
            "rank is %d of 12" % np.linalg.matrix_rank(A))
    cond = np.linalg.cond(A.T @ A)
    if cond > max_cond:
        raise ValueError(
            "rotation axes too poorly spread: normal-matrix condition number "
            "%.3g exceeds %.3g. Full rank is not enough - add orientations, "
            "especially ones whose axes are far from the existing set."
            % (cond, max_cond))
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    M = sol[:9].reshape(3, 3)
    b_g = bg_fixed if fixed else sol[9:]

    resid = b - A @ sol
    dof = max(len(b) - nb, 1)
    sigma = math.sqrt(float(resid @ resid) / dof)

    counts_per_dps = np.linalg.norm(M, axis=0) * math.pi / 180.0
    # Tilt of each column off its nominal axis. This is a cross-axis diagnostic,
    # NOT the Euler angles of the misalignment rotation - do not read it as
    # "2 degrees about X".
    col_tilt = []
    for j in range(3):
        c = M[:, j] / max(np.linalg.norm(M[:, j]), 1e-12)
        e = np.zeros(3)
        e[j] = 1.0
        col_tilt.append(math.degrees(math.acos(min(1.0, abs(c @ e)))))
    return dict(M_g=M, b_g=b_g, M_g_inv=np.linalg.inv(M), sigma_counts=sigma,
                counts_per_dps=counts_per_dps,
                col_tilt_deg=np.array(col_tilt), cond=float(cond),
                n_orientations=len(orientations), bias_fixed=fixed)


def fit_gyro_free_speed(orientations, accel_cal=None, extra_static_gyro=(),
                        iters=60, tol=1e-12):
    """Like `fit_gyro`, but with the platter speed of each ORIENTATION free.

    WHY THIS IS NEEDED, from real data. A gyro's scale cannot depend on which
    way the platter turns: `|M_g u|` is identically `|M_g (-u)|`. So recording
    each axis both ways up measures the one error the ordinary fit is blind to.
    Across six real logs the sign pairs disagreed by **0.65%, 0.57% and 1.61%**
    while the fitted column norms span only 0.62% - so most of that spread was
    the PLATTER, not the sensor, and `fit_gyro` had been absorbing it into the
    scale and the bias (which came out 12 counts from the still-segment mean,
    with a 20.9-count residual against the 0.4 that synthetic data gives).

    Model: `gyro_spin_i = M_g (s_i Omega_i u_i) + b_g` with one unknown `s_i`
    per orientation. Solved by alternating least squares, which converges in a
    handful of passes because each half is linear and the coupling is weak.

    THE GAUGE. `s_i` and the overall size of `M_g` trade off exactly, so one
    constraint has to be imposed: the geometric mean of `s_i` is held at 1, i.e.
    the AVERAGE of the recordings is asserted to be the nominal platter speed.

    WHAT THIS DOES AND DOES NOT RECOVER. Measured on synthetic data carrying the
    real logs' 1.7% speed spread:

    | quantity | fit_gyro | free speed | truth |
    |----------|----------|------------|-------|
    | bias, worst error | 17.8 counts | **0.61 counts** | — |
    | residual | 31.1 counts | **0.77 counts** | — |
    | cross-axis tilts | 0.604/0.680/0.921 | 0.586/0.683/0.928 | 0.588/0.696/0.930 |
    | per-axis scale, worst | 0.402% | 0.365% | — |

    So the bias and the cross-axis terms come back cleanly - a column's
    DIRECTION does not depend on the platter speed at all - and the per-axis
    scale split does not come back **at all**. That last one is a hard
    identifiability limit, not a weakness of this solver: each orientation is
    dominated by one axis, so its `s_i` trades off against that column's norm
    almost exactly, and a sign pair gives two equations (`|col| s_a`,
    `|col| s_b`) in three unknowns. Each axis therefore stays confounded with
    the geometric mean of ITS OWN pair's speeds, and the global gauge ties only
    the product. The measured scale error, 0.365%, tracks the pair-speed spread
    of 0.633% rather than anything about the gyro.

    THE FIX IS IN THE RECORDING, NOT THE MATH: put every orientation in ONE
    file at ONE platter speed. Then all `s_i` are equal, the gauge absorbs the
    single unknown entirely, and the per-axis ratios are determined by the gyro
    alone. Use plain `fit_gyro` for such a log.

    Returns the same keys as `fit_gyro` plus `speeds` (the fitted `s_i`),
    `speed_spread` and `rpm_fitted`.
    """
    n = len(orientations)
    if n < 4:
        raise ValueError("need >=4 orientations, got %d" % n)
    # omega() carries PLATTER_SENSE; split it back into magnitude and unit
    # vector so the per-orientation speed factor has something to scale.
    Om = np.array([o.omega(accel_cal) for o in orientations], float)
    W = np.linalg.norm(Om, axis=1)
    U = Om / W[:, None]
    Gs = np.array([o.gyro_spin for o in orientations], float)
    s = np.ones(n)
    M = b = None
    for _ in range(iters):
        rows, rhs = [], []
        for i in range(n):
            w = s[i] * W[i] * U[i]
            for k in range(3):
                row = np.zeros(12)
                row[3 * k:3 * k + 3] = w
                row[9 + k] = 1.0
                rows.append(row)
                rhs.append(Gs[i, k])
            for k in range(3):                      # this hold's own still run
                row = np.zeros(12)
                row[9 + k] = 1.0
                rows.append(row)
                rhs.append(orientations[i].gyro_static[k])
        for meas in extra_static_gyro:
            meas = np.asarray(meas, float)
            for k in range(3):
                row = np.zeros(12)
                row[9 + k] = 1.0
                rows.append(row)
                rhs.append(meas[k])
        A = np.asarray(rows)
        sol, *_ = np.linalg.lstsq(A, np.asarray(rhs), rcond=None)
        M, b = sol[:9].reshape(3, 3), sol[9:]
        s_new = s.copy()
        for i in range(n):
            d = M @ (W[i] * U[i])
            den = float(d @ d)
            s_new[i] = float((Gs[i] - b) @ d) / den if den > 0 else s[i]
        s_new /= np.exp(np.log(np.abs(s_new)).mean())    # gauge: geomean = 1
        if np.max(np.abs(s_new - s)) < tol:
            s = s_new
            break
        s = s_new

    rows, rhs = [], []
    for i in range(n):
        w = s[i] * W[i] * U[i]
        for k in range(3):
            row = np.zeros(12)
            row[3 * k:3 * k + 3] = w
            row[9 + k] = 1.0
            rows.append(row)
            rhs.append(Gs[i, k])
        for k in range(3):
            row = np.zeros(12)
            row[9 + k] = 1.0
            rows.append(row)
            rhs.append(orientations[i].gyro_static[k])
    for meas in extra_static_gyro:
        meas = np.asarray(meas, float)
        for k in range(3):
            row = np.zeros(12)
            row[9 + k] = 1.0
            rows.append(row)
            rhs.append(meas[k])
    A = np.asarray(rows)
    bvec = np.asarray(rhs)
    sol = np.concatenate([M.reshape(9), b])
    resid = bvec - A @ sol
    # The per-orientation speeds consume n-1 further degrees of freedom.
    dof = max(len(bvec) - 12 - (n - 1), 1)
    sigma = math.sqrt(float(resid @ resid) / dof)
    cond = float(np.linalg.cond(A.T @ A))
    counts_per_dps = np.linalg.norm(M, axis=0) * math.pi / 180.0
    col_tilt = []
    for j in range(3):
        c = M[:, j] / max(np.linalg.norm(M[:, j]), 1e-12)
        e = np.zeros(3)
        e[j] = 1.0
        col_tilt.append(math.degrees(math.acos(min(1.0, abs(c @ e)))))
    return dict(M_g=M, b_g=b, M_g_inv=np.linalg.inv(M), sigma_counts=sigma,
                counts_per_dps=counts_per_dps,
                col_tilt_deg=np.array(col_tilt), cond=cond,
                n_orientations=n, speeds=s,
                speed_spread=float(s.max() / s.min() - 1.0),
                rpm_fitted=np.array([s[i] * orientations[i].rpm
                                     for i in range(n)]))


# ------------------------------------------------------------------ accel fit
def fit_accel(orientations, extra_static=()):
    """Accelerometer scale/misalignment and bias from multi-orientation gravity.

    Every static reading must have magnitude exactly 1 g once corrected:

        | M_a^-1 (a_meas - b_a) | = g

    which is an ellipsoid fit. Solved in the standard quadratic form and then
    factored, so it recovers per-axis scale, cross-axis terms and bias together.

    Unlike the magnetometer - where flat laps sample only a CIRCLE and the fit
    is underdetermined out of plane - a turntable test deliberately visits many
    orientations, so the samples cover a sphere and the fit is well posed. That
    is the whole reason this works here and not there.

    `extra_static` takes additional (3,) static readings at other angles; more
    orientations is strictly better and they cost nothing to record.
    """
    pts = [o.accel_static for o in orientations] + [np.asarray(e, float)
                                                    for e in extra_static]
    P = np.asarray(pts, float)
    if len(P) < 9:
        raise ValueError("ellipsoid fit needs >=9 orientations, got %d" % len(P))
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    # General quadric: ax^2+by^2+cz^2+2dxy+2exz+2fyz+2gx+2hy+2iz = 1
    D = np.c_[x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z,
              2 * x, 2 * y, 2 * z]
    v, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    A = np.array([[v[0], v[3], v[4]],
                  [v[3], v[1], v[5]],
                  [v[4], v[5], v[2]]])
    centre = np.linalg.solve(-A, v[6:9])
    # Translate to the centre and normalise so the surface maps to |.| = g
    k = 1.0 + centre @ A @ centre
    if k <= 0:
        raise ValueError("ellipsoid fit degenerate; orientations too coplanar")
    evals, evecs = np.linalg.eigh(A / k)
    if np.any(evals <= 0):
        raise ValueError("ellipsoid fit not positive definite; add orientations")
    # Transform taking raw counts to m/s^2
    T = evecs @ np.diag(np.sqrt(evals)) @ evecs.T * G0
    radii_counts = G0 / (np.sqrt(evals) * G0)
    resid = np.array([abs(np.linalg.norm(T @ (p - centre)) - G0) for p in P])
    return dict(b_a=centre, T_a=T, lsb_per_g=1.0 / np.sqrt(evals) / 1.0,
                radii_counts=radii_counts,
                resid_ms2=resid, sigma_ms2=float(resid.std()),
                n_points=len(P))


# -------------------------------------------------------------------- lever arm
def lever_per_orientation(orientations, accel_cal=None):
    """Spindle-to-IMU offset PER ORIENTATION, which is all a turntable can give.

    `fit_lever_arm` solves for one r shared by every orientation, and that is
    wrong for this protocol. r is the spindle-to-IMU vector IN BODY AXES, and
    reorienting the box onto a different face changes it - six arbitrary
    placements mean six different r, and the joint fit averages them toward
    zero. On synthetic data with a true 0.150 m radius it returned **0.0066 m**
    with a residual of 1.05 m/s^2 against a 1.83 m/s^2 signal, i.e. it explained
    almost nothing and still printed a confident small number. Only use the
    joint fit when the box genuinely did not move relative to the spindle
    between the segments, such as one orientation recorded at several speeds.

    What IS exact per orientation is the perpendicular component:

        r_perp = -(spin - static)_perp / Omega^2

    and its magnitude must match the ruler radius - projected perpendicular to
    the rotation axis, so at most the measured radius and equal to it when the
    box sits flat. That agreement is the end-to-end check on the whole method:
    the accelerometer scale, the rotation axis and the platter speed all have to
    be right for it to come out. It recovered 0.1500 m on all six synthetic
    faces.

    Returns a list of dicts, one per orientation.
    """
    out = []
    for o in orientations:
        u = o.axis(accel_cal)
        W = rpm_to_rads(o.rpm)
        d = np.asarray(o.accel_spin, float) - np.asarray(o.accel_static, float)
        if accel_cal is not None:
            d = accel_cal["T_a"] @ d
        else:
            d = d / 8192.0 * G0
        dperp = d - u * (u @ d)
        r_perp = -dperp / (W * W)
        err = (None if o.radius_m is None
               else float(np.linalg.norm(r_perp)) - o.radius_m)
        out.append(dict(name=o.name, r_perp=r_perp,
                        radius_m=float(np.linalg.norm(r_perp)),
                        centripetal_ms2=float(np.linalg.norm(dperp)),
                        ruler_m=o.radius_m, ruler_error_m=err, rpm=o.rpm))
    return out


def fit_lever_arm(orientations, accel_cal=None, T_a=None, b_a=None):
    """Lever arm from centripetal acceleration, with alpha identically zero.

    ONLY VALID WHEN EVERY ORIENTATION SHARES THE SAME r IN BODY AXES, which on
    this protocol they do not - see `lever_per_orientation`, which is what
    `calibrate_all` reports and what you should read.

    At constant platter speed there is no angular acceleration, so the only
    rotational term left is

        a_spin - a_static = omega x (omega x r) = -Omega^2 * r_perp

    where r_perp is the component of r perpendicular to the rotation axis.
    Subtracting the static reading in the SAME orientation also removes gravity
    and any accelerometer bias exactly, with no modelling at all.

    Each orientation constrains r only within the plane perpendicular to its own
    axis, so several non-parallel axes are needed to pin all three components -
    which the multi-angle protocol provides anyway.

    This is a much cleaner measurement than the car can offer: on the road
    omega^2 and alpha are correlated and both are small, and the fit came out
    +-0.584 m from a planar drive. Here alpha is exactly zero and Omega^2 is
    large and known.

    ONE CONTAMINANT, AND IT ARGUES FOR THE FASTEST PLATTER SPEED. The static
    reading is taken at one azimuth, while the spin mean has gravity averaged
    around the cone, so on a platter tilted by beta the difference carries an
    extra `g sin(beta)` perpendicular to the axis - 0.171 m/s^2 at one degree,
    against a centripetal signal of 1.83 m/s^2 at 0.15 m and 33 1/3 RPM, so 9%.
    The signal goes as Omega^2 and the contaminant does not: at 78 RPM the same
    tilt costs 1.7%. So run the lever arm at the highest speed the deck has, and
    take `axis_from_two_speeds()`'s r_perp as the check, since that one is immune
    to tilt entirely.
    """
    rows = []
    rhs = []
    if accel_cal is not None:
        T_a, b_a = accel_cal["T_a"], accel_cal["b_a"]
    for o in orientations:
        u = o.axis(accel_cal)
        W = rpm_to_rads(o.rpm)
        da = o.accel_spin - o.accel_static
        if T_a is not None and b_a is not None:
            # Bias cancels in the difference, so only the scale matters here.
            da = T_a @ da
        else:
            da = da / 8192.0 * G0            # datasheet +-4 g fallback
        # -Omega^2 (I - u u^T) r = da
        Pperp = np.eye(3) - np.outer(u, u)
        rows.append(-W * W * Pperp)
        rhs.append(da)
    A = np.vstack(rows)
    b = np.concatenate(rhs)
    if np.linalg.matrix_rank(A) < 3:
        raise ValueError("rotation axes too nearly parallel to resolve r; "
                         "rank %d of 3" % np.linalg.matrix_rank(A))
    r, *_ = np.linalg.lstsq(A, b, rcond=None)
    resid = b - A @ r
    dof = max(len(b) - 3, 1)
    cov = np.linalg.inv(A.T @ A) * float(resid @ resid) / dof
    return dict(r=r, sigma=np.sqrt(np.diag(cov)),
                resid_ms2=float(np.sqrt(float(resid @ resid) / len(b))))


def orientation_from_series(name, t_static, accel_static, gyro_static,
                            t_spin, accel_spin, gyro_spin, rpm=RPM_33,
                            radius_m=None, accel_cal=None):
    """Build an Orientation from raw time series, the way a log provides them.

    Takes the means for the fits and the rotation axis from the STATIC segment
    (see `axis_from_static`, and never from the spinning mean).  Callers with a
    ramp of two or more revolutions should prefer `axis_from_rate_sweep`, which
    `turntable_log.orientations` does. Also records the platter tilt
    and the centripetal magnitude as diagnostics: the tilt is now the only error
    left in the axis, and the centripetal magnitude should agree with Omega^2 r
    for the radius you measured with a ruler.
    """
    beta, amp, verdict = check_platter_level(t_spin, accel_spin, rpm)
    u = axis_from_static(accel_static, accel_cal)
    o = Orientation(name,
                    np.mean(accel_static, axis=0), np.mean(gyro_static, axis=0),
                    np.mean(accel_spin, axis=0), np.mean(gyro_spin, axis=0),
                    rpm=rpm, radius_m=radius_m, axis_override=u)
    o.platter_tilt_deg = beta
    o.platter_verdict = verdict
    # The centripetal magnitude, in m/s^2, as the independent check against the
    # ruler: it should be Omega^2 * r_perp, and r_perp <= the measured radius.
    d = o.accel_spin - o.accel_static
    if accel_cal is not None:
        d = accel_cal["T_a"] @ d
    else:
        d = d / 8192.0 * G0
    o.centripetal_ms2 = float(np.linalg.norm(d - u * (u @ d)))
    o.axis_tilt_from_centripetal_deg = math.degrees(
        math.atan2(o.centripetal_ms2, G0))
    return o


# --------------------------------------------- the accel cal already in hand
# The accelerometer calibration already in hand: the six-face hand-held run in
# sample_logs/TLM002_accel_cal.CSV, compiled into the firmware as FUSE_ACCEL_*
# and mirrored by estimator_tab.FW_TA_DIAG / FW_BA. Keep those three in step.
FW_LSB_PER_G = (8257.3, 8236.0, 8238.3)
FW_BIAS_COUNTS = (85.2339983, -63.5850514, -113.507565)


def accel_cal_known():
    """The compiled-in accelerometer calibration, in `fit_accel`'s own format.

    Pass this to `calibrate_all` for a GYRO-ONLY session, which is the normal
    case now that per-axis scale and bias are measured. The gyro fit needs an
    accelerometer calibration only to point the rotation axis, and this one is
    good to 0.03% on scale - re-deriving it would cost nine more static
    orientations for no gain.

    DIAGONAL ONLY. The cross terms are exactly what six hand-held faces could
    not resolve, so using this leaves the axis direction about 0.15 deg out and
    that error lands in the gyro column tilts. If the cross-axis terms are the
    number being chased, record the full static set instead (STEP 2).
    """
    return dict(T_a=np.diag([G0 / s for s in FW_LSB_PER_G]),
                b_a=np.asarray(FW_BIAS_COUNTS, float),
                lsb_per_g=np.asarray(FW_LSB_PER_G, float),
                radii_counts=np.asarray(FW_LSB_PER_G, float),
                resid_ms2=np.zeros(0), sigma_ms2=0.0255, n_points=0,
                from_firmware=True)


# ------------------------------------------------------------------ all of it
def calibrate_all(orientations, extra_static=(), accel_cal=None):
    """Run the fits in the ONLY order that works, and report everything.

    Accelerometer first, because the gyro fit and the lever-arm fit both take
    their rotation axis from the accelerometer and an uncalibrated one tilts it
    by the bias angle. Then the gyro. Then the lever arm, which needs the accel
    scale to turn a count difference into m/s^2.

    Getting this order wrong is not loud - it leaves the gyro bias a couple of
    counts out and everything else looking fine.

    `accel_cal` skips the ellipsoid fit and uses a calibration already in hand:
    pass `accel_cal_known()` for a gyro-only run. Left as None, the ellipsoid is
    fitted here and at least nine static orientations are required.

    The lever arm comes back PER ORIENTATION, because that is the only form a
    turntable can honestly produce once the box has been reoriented - see
    `lever_per_orientation`.
    """
    acc = (accel_cal if accel_cal is not None
           else fit_accel(orientations, extra_static))
    gyr = fit_gyro(orientations, accel_cal=acc)
    lev = lever_per_orientation(orientations, accel_cal=acc)
    return dict(accel=acc, gyro=gyr, lever=lev)


def report(cal):
    """Human-readable summary, in the units the rest of the project uses."""
    a, g, l = cal["accel"], cal["gyro"], cal["lever"]
    lsb = np.array([G0 / np.linalg.norm(a["T_a"][:, j]) for j in range(3)])
    src = ("compiled-in, not fitted from this run" if a.get("from_firmware")
           else "|a| residual %.4f m/s^2 over %d orientations"
                % (a["sigma_ms2"], a["n_points"]))
    out = ["accelerometer",
           "  LSB per g, per axis : %s" % np.round(lsb, 1),
           "  bias, counts        : %s" % np.round(a["b_a"], 2),
           "  source              : %s" % src,
           "gyro",
           "  counts per deg/s    : %s" % np.round(g["counts_per_dps"], 4),
           "  bias, counts        : %s" % np.round(g["b_g"], 3),
           "  cross-axis tilt     : %s deg" % np.round(g["col_tilt_deg"], 2),
           "  residual            : %.2f counts (conditioning %.3g)"
           % (g["sigma_counts"], g["cond"]),
           "spindle-to-IMU radius, per orientation (the end-to-end check)"]
    for e in l:
        line = ("  %-10s %.4f m from %.3f m/s^2 at %.1f RPM"
                % (e["name"], e["radius_m"], e["centripetal_ms2"], e["rpm"]))
        if e["ruler_error_m"] is not None:
            line += "   ruler %.4f m, %+.4f m" % (e["ruler_m"],
                                                  e["ruler_error_m"])
        out.append(line)
    return "\n".join(out)


# --------------------------------------------------------------------- protocol
PROTOCOL = """Full gyro calibration on a turntable, step by step

WHAT THIS RUN PRODUCES

The gyro matrix M_g (nine terms) and bias b_g (three), which become one
`CAL MG` line and one `CAL BG` line uploaded to the car. That is the whole
deliverable. The accelerometer's per-axis scale and bias are already measured
and compiled in, and the car's lever arm is a tape measurement, so neither is
what you are here for.

Two extras, both nearly free once the deck is out:
  * the accelerometer CROSS terms, which six hand-held faces could not separate
    from a tilted box - costs 9+ extra STATIC orientations, no platter time, and
    is the only way those terms are ever getting measured (STEP 2);
  * the spindle-to-IMU radius, which is the end-to-end check that the scale,
    the axis and the platter speed are all right - and is NOT the car's lever
    arm; see the warning at the bottom.

WHAT THE FIRST SIX LOGS TAUGHT (2026-10-07, 33 1/3 RPM, one file per axis)

Read this before recording anything else; it is all measured, not guessed.

  * **Record every orientation at TWO platter speeds without moving the box.**
    This is the single most valuable change. With one speed, the rotation axis
    inherits the platter tilt - 0.577 degrees on those logs - and that tilt sets
    a floor of `1.5 * tan(0.577 deg) = 1.5%` on any cross-axis term, which is
    larger than every cross term in the data. So the first six logs could not
    measure the cross terms **at all**, and no amount of extra holds at one
    speed would have changed that. Two speeds give the axis exactly
    (`axis_from_two_speeds`: 0.011 degrees against a 2 degree tilt).
  * **One file, all orientations.** Separate files are not wrong, but one file
    is one platter speed, and then the per-axis scale ratios do not depend on
    speed repeatability at all.
  * **Keep each axis BOTH ways up.** `|M_g u|` is identically `|M_g (-u)|`, so a
    plus/minus pair measures the platter speed with no stopwatch. On these logs
    the pairs agreed to 0.07%, 0.01% and 0.05% - which is how we know the speed
    was steady and the scale spread is the sensor.
  * **The 30 s still segments are the bias measurement.** Do not skip them, and
    do not let the fit vote on the bias afterwards - `turntable_log.fit` holds
    b_g at the still-run mean, because letting the spin rows vote moved it 12.7
    counts on Z.

BEFORE YOU START - five things, two of which void the run

  1. ALIGNMENT DOES NOT NEED TO BE GOOD. The rotation axis is taken from the
     data, never from your mounting, so no angle has to be measured or held.
     Sloppy angles are in fact BETTER: the fit needs the axes SPREAD, not
     accurate, and sloppiness makes them less coplanar, which improves
     conditioning. The only two rules are:
       * do not disturb the device between its static and spinning segments;
       * do not leave all the orientations in one plane.
  2. LET THE CODE PICK THE AXIS. `turntable_log.orientations()` takes the best
     estimator each segment supports: `axis_from_rate_sweep` where the ramp
     spans two or more revolutions, `axis_from_static` otherwise, and
     `axis_from_two_speeds` (exact) when one orientation was held at two speeds.
     NEVER the spinning mean - the Omega^2 r term is constant in body axes,
     does not average out, and tilts it by atan(Omega^2 r / g): 10.56 degrees at
     0.15 m and 33 1/3 RPM, which looked entirely reasonable and gave a 19.6%
     scale error with 11-13 degrees of invented cross-axis coupling.
  3. VERIFY THE PLATTER SPEED FIRST. It is the accuracy floor and nothing in the
     fit can detect it being wrong - a 1% slow belt drive returns a confident 1%
     wrong scale. Mark the platter, time 100 revolutions: 180.0 s at 33 1/3,
     133.3 s at 45, 76.9 s at 78. Write the measured figure down; if it differs
     from nominal, pass the TRUE rpm to `Orientation`, since every rate in the
     fit is referenced to it.
  4. POWER THE UNIT UP STATIONARY. The firmware spends its first five still
     seconds measuring gyro bias, holding the HUD fully lit while it waits and
     giving up after 30 s if the box is moving. It does not touch the raw
     channels this fit uses, so a failed window cannot spoil the log - but a
     completed one means the FUSED channels in the same file are usable as a
     sanity check, and the lit display is a free "it is running" indicator.
  5. ONE CONTINUOUS RECORDING for the whole session. Do not stop and restart
     between orientations. Segmenting one file afterwards is easy; matching up
     files that each start their own clock is not.

STEP 1 - six spinning orientations at 33 1/3 RPM. This is the calibration.
  Per orientation, recording CONTINUOUSLY throughout:
      30 s stationary              <- this is what pins the bias
      accelerate to speed          <- keep this, see below
      hold, 30-60 s
      decelerate to rest           <- keep this too
      20 s stationary

  Six clearly-different attitudes. Roughly the six faces - each axis up, then
  each axis down - is a convenient way to get a well-spread set, and precision
  is not wanted. Six gives a normal-matrix condition number near 2 and recovers
  gyro scale to ~0.001 counts/(deg/s). Four can pass the rank test and still be
  useless: a synthetic 4-point set returned a scale error of 826 counts/(deg/s),
  which is why `fit_gyro` checks conditioning and not just rank.

  WHY THE STATIC SEGMENTS MATTER AS MUCH AS THE SPINNING ONES. omega is
  identically zero in them, so they measure b_g directly. With the spinning rows
  alone, bias trades off against the columns of M_g and came out 3-6 counts
  wrong on synthetic data where including the static rows got it to a fraction
  of a count. Thirty still seconds per orientation is the cheapest accuracy in
  this entire procedure.

  KEEP THE RAMPS. At constant speed alpha is exactly zero, so the hold isolates
  omega x (omega x r). The ramps are the only place alpha is non-zero, and so
  the only clean measurement of the alpha x r term - which the car cannot
  separate at all, because on the road omega^2 and alpha are correlated.

  ON HOLD LENGTH: stop worrying about it. Single-sample gyro noise is 0.041
  deg/s (2.69 counts), so a 30 s hold at 40 Hz averages to 0.078 counts, which
  is 0.0006% of 200 deg/s. 180 s gets 0.032 counts. Both are already far below
  the platter-speed uncertainty, so the extra 150 s buys nothing measurable.
  Spend that time on STEP 2 instead.

STEP 2 - (optional) many static-only orientations, no platter time at all
  The half that is easy to under-do, and the only route to the accelerometer
  cross terms. The accelerometer fit is an ellipsoid fit and needs AT LEAST NINE
  orientations; six are rejected. But static readings need no spinning - set the
  device at an arbitrary angle on the bench and record 20-30 s.

  Collect 10-15 at whatever angles are convenient and pass them as
  `extra_static`. They cost a few minutes. If you skip this step, call
  `calibrate_all(spinning, accel_cal=accel_cal_known())` and the compiled-in
  diagonal calibration is used instead, which costs the axis direction about
  0.15 deg.

  So: gyro wants few-but-spinning, accelerometer wants many-but-static. Decouple
  them rather than spinning fifteen times.

STEP 3 - EVERY orientation at 45 RPM too, in the same file, without
         touching the box between the two holds
  Originally written as "two or three orientations as a linearity check". The
  first six logs showed it is much more than that, and it is now the step that
  decides whether the cross-axis terms are measurable:

      30 s still -> ramp -> 33 1/3 hold -> ramp down -> 45 hold -> ramp down
      -> 20 s still

  all in one continuous recording, with the box untouched throughout. Then
  `axis_from_two_speeds()` separates gravity from the centripetal term exactly,
  because gravity does not scale with speed and the centripetal goes as
  Omega^2 - and the platter tilt stops mattering, which is what the 1.5% cross
  term floor was.

  It is still a linearity check as well: the scale MUST match between 200 and
  270 deg/s. A difference that goes the same way at both speeds points at the
  platter speed rather than at the gyro.

  It also hands back r_perp per orientation for free, so the ruler check of
  STEP 5 comes with no extra work.

STEP 4 - (optional) 78 RPM, which does fit
  468 deg/s against a +-500 deg/s range: 30654 counts of 32767, 6.9% spare.
  Worth doing, because it widens the linearity span from 1.35x to 2.34x and the
  centripetal term for STEP 5 grows with Omega^2 - 10.0 m/s^2 at 0.15 m radius.
  Discard any orientation where an axis reads +-32767, which is saturation
  rather than data.

STEP 5 - mount the IMU well off the spindle, and measure the radius
  Centripetal acceleration scales with radius: at 0.15 m it is 1.83 m/s^2 at
  33 1/3 and 3.33 at 45, against accelerometer noise near 0.026. Measure the
  radius with a ruler for every orientation - not for the fit, which does not
  need it, but because `report()` prints the radius it RECOVERED per orientation
  and that comparison is the one end-to-end check in the procedure: the
  accelerometer scale, the rotation axis and the platter speed all have to be
  right for it to come out. It recovered 0.1500 m on all six synthetic faces.

  Expect the recovered value to be at most the ruler figure - it is the
  component perpendicular to the rotation axis - and equal to it when the box
  sits flat. Do NOT read `fit_lever_arm`'s single three-vector: r is the
  spindle-to-IMU vector in BODY axes, so reorienting the box changes it, and the
  joint fit averages six different vectors toward zero (0.0066 m against a true
  0.150 m, with a residual explaining almost nothing).

STEP 6 - fit, check, upload
  `turntable_log.py` does the segmentation - it finds the still runs and the
  spin holds, matches them by ATTITUDE rather than by time (the box gets flipped
  mid-log and the run before a hold may be 90 degrees from the run after it),
  and picks the axis estimator each segment can support:

      python turntable_log.py "sample_logs/TLM*turntable*.CSV"    # the report
      python turntable_result.py "sample_logs/TLM*turntable*.CSV" # the CAL lines

  `turntable_result.py` is the one to trust for what to upload: it jackknifes
  over the orientations, applies the platter-tilt floor, and zeroes the
  cross-axis terms the data does not support rather than shipping them.

  By hand it is:

      cal = calibrate_all(spinning, accel_cal=accel_cal_known())
      print(report(cal))

  or, with the full static set from STEP 2:

      cal = calibrate_all(spinning, extra_static=static_means)

  ACCEPT IT ONLY IF ALL OF THESE HOLD:
    * conditioning well under 100 - six spread faces give about 2, and
      `fit_gyro` refuses anything past 1e4;
    * counts per deg/s within a few percent of the nominal 65.5 on all three
      axes, with no axis an outlier;
    * cross-axis column tilts of at most a few degrees. Ten degrees is a
      mounting or segmentation problem, not a sensor property;
    * residual of the order of a count. A large one means the segments were
      mis-cut, and a ramp left inside a hold is the usual cause;
    * the 45 RPM scale agreeing with 33 1/3 (STEP 3);
    * the plus/minus pairs of each axis agreeing once the BIAS IS SUBTRACTED.
      Comparing |mean(G)| with the bias still in it manufactures a difference of
      exactly 2|b_axis| - 0.62%, 0.56% and 1.58% on these logs, which reads
      convincingly like a belt-drive speed problem and is not one;
    * a POSITIVE diagonal in M_g. A negative one means the platter rotation
      sense is wrong (see `PLATTER_SENSE`) and every rate the firmware computes
      would come out backwards;
    * the recovered radius matching the ruler on every orientation (STEP 5).
      This is the check that catches a wrong platter speed, which nothing in
      the gyro fit itself can see.

  THEN CONVERT THE CONVENTION. This module fits `gyro_counts = M_g omega + b_g`,
  i.e. SI -> counts. The firmware wants `omega = M_g (counts - b_g)`, counts ->
  SI, so what gets uploaded is `cal["gyro"]["M_g_inv"]`, NOT M_g. The Estimation
  tab's "Paste turntable M_g / T_a..." button inverts it for you
  (`estimator_tab.invert_turntable`) - use that rather than doing it by hand.

  Upload with `CAL MG <9 row-major>`, `CAL BG <3>`, then `CAL SAVE`, then `CAL?`
  to read back and confirm. Read-back is compared to about one part in a
  million, which is why the dump carries five decimals.

Finally seed the estimator with `EkfFull.seed_from_calibration()`, which sets P
from these uncertainties and Q from physical drift rates. Do NOT seed the lever
arm from this test: here r runs spindle-to-IMU and changes every time the box is
reoriented, while in the car it runs centre-of-mass-to-IMU and is fixed. They
are different quantities, and `CAL R` wants the car's tape measurement.
"""


def scale_from_sign_pairs(orientations, b_g, accel_cal=None):
    """Per-axis counts/(deg/s) WITHOUT using any rotation-axis estimate.

    `|mean(G) - b_g| / Omega` is the measured rate magnitude, which equals
    `|M_g u|`. For an orientation whose axis is near a body axis that is the
    column norm, with a second-order error in (cross term x tilt) - and
    averaging the plus and minus run of the same axis cancels the first-order
    part of it.

    This matters because it does not depend on knowing the axis, and the axis is
    the weakest thing in the measurement. On the 45 RPM log the twelve-parameter
    fit put the X scale at 65.29 while this gives 65.62, and the twelve-parameter
    one is wrong: its axes came from 0.7-revolution ramps that the gravity cone
    had not averaged out. Across two sessions at two speeds this estimator
    agrees with itself to 0.08%, 0.02% and 0.005% on X, Y and Z.

    Returns {axis: dict(counts_per_dps, plus, minus, diff_frac, n)}.
    """
    if accel_cal is None:
        accel_cal = accel_cal_known()
    b_g = np.asarray(b_g, float)
    rows = {}
    for o in orientations:
        u = o.axis(accel_cal)
        k = int(np.argmax(np.abs(u)))
        sgn = "+" if u[k] > 0 else "-"
        rate = np.linalg.norm(np.asarray(o.gyro_spin, float) - b_g)
        cpd = rate / rpm_to_dps(o.rpm)
        rows.setdefault("XYZ"[k], {}).setdefault(sgn, []).append(cpd)
    out = {}
    for ax, d in rows.items():
        p = float(np.mean(d["+"])) if "+" in d else None
        m = float(np.mean(d["-"])) if "-" in d else None
        vals = [v for v in (p, m) if v is not None]
        out[ax] = dict(counts_per_dps=float(np.mean(vals)), plus=p, minus=m,
                       n=len(vals),
                       diff_frac=(None if p is None or m is None
                                  else (m - p) / p))
    return out
