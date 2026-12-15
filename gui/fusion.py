# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""IMU/GPS fusion for lap timing: calibration plus a 6-state EKF.

This is the reference implementation. It runs in the GUI over recorded logs and
is what the firmware port gets checked against, so the structure deliberately
mirrors what the Due can do: fixed state size, no matrix library, no allocation
in the update path.

WHAT THE IMU BUYS

Previously nothing propagated between GPS fixes, so a bad or missing fix was
simply a hole. Here the IMU carries the state forward and GPS only corrects it,
so a rejected fix costs accuracy rather than continuity. Measured on the testbed
log by holding out every fix for a fixed interval and comparing against the
withheld GPS, this beats holding the last known position by about 1.7x at 2 s
and 2.6x at 5 s.

HOW MANY STATES, AND WHY NOT MORE

The Due is a Cortex-M3 with NO FPU, so every float operation is
software-emulated and state dimension is a hard budget. A textbook 15-state INS
EKF costs roughly 8 ms per update - 32% of the CPU at 40 Hz - and is
unaffordable alongside logging and telemetry.

But the binding constraint turned out to be observability, not arithmetic. The
obvious question with three-axis sensors is whether six bias and six scale terms
belong in the state. They do not, for two separate reasons.

First, only two IMU-derived scalars enter 2D vehicle dynamics: yaw rate about
the vehicle vertical, and longitudinal specific force. A per-axis gyro X or Y
bias has no path into N/E/v/psi here, so as a state it would be structurally
unobservable and would merely random-walk on its own process noise. The
three-axis biases are still handled - at boot, where every axis is directly
observable at rest and measured far better than it could be in flight. On the
testbed log the gravity direction scatters only 0.06 deg at rest and gyro bias
comes out with sd 0.9..5.0 counts over a 36 s still window.

Second, even the two projected channels will not support bias AND scale
together. Three attempts were removed, and each announced itself the same way:
a state sitting exactly on its clamp.

  * PITCH vs ACCEL BIAS. Both enter the longitudinal channel as a constant
    (d/d(pitch) = -a_up ~ -9.8, d/d(bias) = -1), so nothing here separates them
    and they settled at opposite limits. `accel_bias` survives and now means the
    whole longitudinal offset - sensor bias AND mean body pitch together.
  * GYRO BIAS vs GYRO SCALE. Near-degenerate while yaw rate stays small. Scale
    ran to its 0.5 floor, implying 7.06 counts/(deg/s) - precisely the figure
    the deliberately-rejected windowed regression gives - while bias ran to
    -11.6 counts to cancel it.
  * ROLL and ACCEL SCALE. Both live in the lateral channel, whose measured
    a_lat-vs-v*omega slope is 0.827 rather than 1.000. That ~17% mismatch is
    about the size of the gyro-scale uncertainty itself, so the lateral relation
    cannot be trusted tightly enough to drive a state; asking it to was
    overfitting, and both pinned.

So scale factors are NOT estimated in flight. That is a finding, not a shortcut:
calibration measures them better, because integrating whole laps averages over
exactly the noise that defeats the filter, and gravity pins the accelerometer to
1.005 g. The filter tracks what actually drifts - the two biases - and leaves
scale alone. Scale is re-derived by re-running `calibrate()`, which is cheap and
can be done once per session.

THE IMU IS NOT AT THE CENTRE OF MASS

The accelerometer sits off the CoM, so it also reads alpha x r and
omega x (omega x r). In full, with the vehicle triad (fwd, left, up):

  a_fwd = a_fwd_com + alpha_y*r_z - alpha_z*r_y
                    - r_x(wy^2+wz^2) + r_y*wx*wy + r_z*wx*wz
  a_lat = a_lat_com + alpha_z*r_x - alpha_x*r_z
                    + r_x*wx*wy - r_y(wx^2+wz^2) + r_z*wy*wz
  a_up  = a_up_com  + alpha_x*r_y - alpha_y*r_x
                    + r_x*wx*wz + r_y*wy*wz - r_z(wx^2+wy^2)

The gyro is unaffected - angular rate is identical everywhere on a rigid body -
so this is an accelerometer-only correction, and since the mount does not move,
r is a constant to calibrate once per installation rather than a state.

ALL THREE COMPONENTS MATTER, r_z included. Under *pure planar* motion r_z drops
out of every channel, but that describes a car which never rolls or pitches. A
real one does, and r_z then enters the horizontal channels through
(alpha_y + wx*wz) and (-alpha_x + wy*wz).

Those turn out to be the LARGEST regressors in the whole fit. On the testbed log
their rms is 0.98 and 0.71, against just 0.099 for the r_x regressor
-(wy^2+wz^2), because road bumps drive far bigger roll and pitch angular
accelerations than cornering drives yaw rate. So r_z is the best-determined
component, not the marginal one. Fitting all three against all three channels:

    r = (+0.190, +0.438, -0.152) m, sigma (0.036, 0.036, 0.016)

where a planar-only fit of r_x and r_y managed +-0.584 m and could not
distinguish the arm from zero at all. Including roll and pitch is what makes the
lever arm measurable.

Magnitude: at racing yaw rates (60 deg/s with brisk transitions) and r = 1 m the
terms reach 1.1 and 2.0 m/s^2, the same order as the accelerations being
measured. Validated by injection - r = (1.5, -0.4, 0.6) m put into the log comes
back exactly, and correcting a planar (1.5, -0.4) took 5 s-outage dead reckoning
from 10.0 m to 5.5 m.

One caveat on r_y: its regressor -(wx^2+wz^2) is dominated by yaw, and in a
one-directional loop wz^2 correlates with cornering, as does gravity leakage
from body roll. So r_y may be absorbing roll leakage rather than pure geometry.
r_x and r_z do not have that problem.

NON-GAUSSIAN GPS

About 4% of samples in real logs are corrupt rather than merely noisy - heading
has reached 45345 deg and speed 3.4 million mph from spliced NMEA. Every
correction is gated on its normalised innovation squared against a chi-square
threshold, and a failing fix is down-weighted rather than trusted or silently
dropped. The gate adapts to the filter's current uncertainty, which a fixed mph
threshold cannot. It also must never be able to lock the filter out - see
`_update`.

NOT INCLUDED: THE MAGNETOMETER

A tilt-compensated compass (cross the field with gravity for the horizontal
frame) would give absolute heading that never drifts, available at zero speed
where GPS course is useless - exactly where this filter is weakest. It is not
wired in because this magnetometer cannot currently support it. Fitted in the
car over 4 laps: hard-iron offset [8.7, 155.7, 17.1] counts, where the Y term
alone is 3x the field radius; field radius 52.7 counts = 15.8 uT at the assumed
0.3 uT/LSB against ~47 uT actually present; 13.2% radius spread after offset
removal. Heading against GPS course came out median 11.2 deg but p90 122.8 deg,
so it is intermittently garbage, not merely distorted.

Note also that flat laps CANNOT calibrate it: rotating only about the vertical
samples a circle, not a sphere, so an ellipsoid fit is underdetermined out of
plane. It needs a bench calibration through multiple orientations for
scale/soft-iron, plus an in-car run for hard-iron. Declination does not need a
full world magnetic model - it is +11.6 deg E at the testbed and +11.2 at
Chuckwalla, drifting ~0.1 deg/year, so one constant per track is plenty.
"""

import math

import numpy as np

# ---------------------------------------------------------------- constants
# Raw-register scaling. DATASHEET values, and the hardware confirms them: at
# rest |a| reads 8188 counts = 0.9995 g, and gyro noise is 0.041 deg/s. The
# firmware reads the sensor registers directly, so the configured range is the
# range you get - no undocumented scaling, no bias auto-tracking, no hidden
# filtering. Logs recorded before 2026-10-02 came off a different path whose
# effective gyro scale was 3.45 counts/(deg/s), not 65.5.
ACCEL_LSB_PER_G = 8192.0          # +-4 g, datasheet
GYRO_LSB_PER_DPS = 65.5           # +-500 dps, datasheet


G0 = 9.80665
MPH_TO_MS = 0.44704
DEG = math.pi / 180.0

(I_N, I_E, I_V, I_PSI, I_BG, I_BA) = range(6)
NX = 6

# GPS course is meaningless when nearly stopped and Doppler speed noise is
# one-sided, so both are gated on speed. 3 mph is this receiver's measured
# stationary-noise ceiling - the same figure as the firmware's LAP_MIN_SPEED_MPH.
MIN_SPEED_FOR_COURSE = 3.0 * MPH_TO_MS

CHI2_99 = {1: 6.635, 2: 9.210}    # gate thresholds by degrees of freedom

# Measurement noise defaults come from the receiver, measured rather than
# assumed, and it is much better than a typical module: position scatters 0.12 m
# median (p95 0.24) about its own smoothed track, per-fix noise is ~0.1 m
# 1-sigma, and Doppler speed noise is 0.05 m/s, all at 20 Hz. Setting these
# loose is not conservative - a 5 m sigma told the filter to trust its own
# propagation over a decimetre-accurate fix and it tracked 10 m out.

# Low-pass coefficient for the yaw rate used by the lever-arm terms, ~0.25 s at
# 40 Hz. Needed because the alpha x r term requires a derivative of the gyro.
# Measured: unsmoothed alpha noise is 0.107 rad/s^2, which at r = 1 m injects
# 0.11 m/s^2; a 0.25 s smoother cuts it to 0.031 against a p95 real signal of
# 0.469 rad/s^2, so roughly 15:1. The w^2 term needs no derivative at all.
LEVER_LP = 0.09

# Outright rejection thresholds, in PHYSICAL UNITS - see `update_speed` for
# what a threshold on the normalised innovation does instead. A corrupt fix is
# hundreds of metres or millions of mph out; a filter that has merely drifted is
# metres or m/s out, and only a physical threshold tells those apart.
REJECT_POS_M = 25.0
REJECT_SPD_MS = 20.0

# Consecutive rejections after which the filter stops blaming the sensor and
# reopens its own covariance instead. See `_update`.
GATE_LOCKOUT = 25

# What the diagonal is reopened TO when the gate locks out - absolute values,
# not a multiple of the current covariance, so the recovery cannot run away.
P_REOPEN = np.array([100.0, 100.0, 9.0, (45 * DEG) ** 2, 4.0, 0.25])


class Calibration:
    """Mount orientation and sensor scale factors.

    `up`, `fwd`, `lat` are unit vectors in IMU axes forming a right-handed triad
    (fwd x lat = up, so `lat` points LEFT). `up` comes from gravity while the car
    is still; `fwd`/`lat` need motion, because nothing at rest reveals which way
    the box points in the horizontal plane.
    """

    def __init__(self):
        self.up = np.array([0.0, 0.0, 1.0])
        self.fwd = np.array([1.0, 0.0, 0.0])
        self.lat = np.array([0.0, 1.0, 0.0])
        self.gyro_bias = np.zeros(3)
        # Signed deg/s per count, and the sign matters: the sense of rotation
        # about the mount's up axis depends on how the box is fitted, and
        # getting it wrong would steer the filter the wrong way out of every
        # corner. Default is the datasheet 65.5 counts/(deg/s) for the raw
        # register path, negative because
        # `up` and clockwise-positive heading have opposite handedness here.
        self.gyro_k = -1.0 / GYRO_LSB_PER_DPS
        self.accel_k = 1.0
        self.gps_lag = 0.22        # s, measured: imuSampleUtc - gpsFixTime
        # Vector from the vehicle centre of mass to the IMU, (forward, left, up)
        # in metres. See the module docstring for the full correction; r_z is
        # unobservable only under pure planar motion, and a real car rolls and
        # pitches, which makes r_z the best-determined component of the three.
        #
        # Defaults to zero. Fitted on the testbed log it is
        # (+0.190, +0.438, -0.152) m, sigma (0.036, 0.036, 0.016) - significant,
        # but r_y there may be absorbing roll-induced gravity leakage rather
        # than geometry, so measure this per installation rather than inherit it.
        self.r_imu = np.zeros(3)
        self.ok = False

    def gyro_axes(self, g):
        """(forward, lateral, vertical) gyro components, bias removed."""
        g = np.asarray(g) - self.gyro_bias
        return float(g @ self.fwd), float(g @ self.lat), float(g @ self.up)

    def accel_axes(self, a):
        """(forward, lateral, vertical) specific force in m/s^2, at the IMU."""
        a = np.asarray(a) / ACCEL_LSB_PER_G * G0 * self.accel_k
        return float(a @ self.fwd), float(a @ self.lat), float(a @ self.up)

    def accel_at_com(self, a, w, alpha):
        """(forward, lateral) specific force moved to the centre of mass.

        `w` and `alpha` are the FULL angular rate and angular acceleration
        vectors in vehicle axes (rad/s, rad/s^2) - not just yaw, because the
        roll and pitch terms are what carry r_z. The vertical channel is not
        returned since nothing downstream uses it.
        """
        af, al, _ = self.accel_axes(a)
        rx, ry, rz = self.r_imu
        wx, wy, wz = w
        ax, ay, az = alpha
        # Subtract the lever-arm contribution to get back to the CoM.
        af -= (ay * rz - az * ry - rx * (wy * wy + wz * wz)
               + ry * wx * wy + rz * wx * wz)
        al -= (az * rx - ax * rz + rx * wx * wy
               - ry * (wx * wx + wz * wz) + rz * wy * wz)
        return af, al

    def __str__(self):
        return ("up=[%.4f %.4f %.4f] tilt=%.1fdeg  fwd=[%.4f %.4f %.4f]\n"
                "  gyro bias=[%.2f %.2f %.2f] counts, scale=%.2f counts/(deg/s)\n"
                "  accel scale=%.4f, gps lag=%.3f s"
                % (*self.up, math.degrees(math.acos(min(1.0, abs(self.up[2])))),
                   *self.fwd, *self.gyro_bias, abs(1.0 / self.gyro_k),
                   self.accel_k, self.gps_lag))


# ------------------------------------------------------------- calibration
def _interp_invalid(x, valid, t):
    """Replace invalid samples by interpolation from the valid ones.

    Needed before any derivative or smoothing. A mask keeps outliers out of the
    SELECTION but not out of a np.gradient or np.convolve computed across them:
    one 3.4-million-mph sample corrupts its valid neighbours too, and once a
    smoothed predictor carries values of 1e5 the least-squares slope collapses
    to ~1e-5. That is what made the longitudinal fit read 0.000 instead of 1.
    """
    x = np.array(x, float)
    if valid.all() or valid.sum() < 2:
        return x
    x[~valid] = np.interp(t[~valid], t[valid], x[valid])
    return x


def calibrate_static(accel, gyro, still):
    """Gravity direction and gyro biases from a no-motion window.

    This is the "no motion please" step. Medians, not means: a single torn
    I2C read inside the window would drag a mean badly, and these logs carry
    them at about 4%. Returns (up, gyro_bias, g_counts) or None.
    """
    if still.sum() < 40:
        return None
    g = np.median(accel[still], axis=0)
    n = np.linalg.norm(g)
    if not (0.7 * ACCEL_LSB_PER_G < n < 1.3 * ACCEL_LSB_PER_G):
        return None               # not actually still, or the scale is wrong
    return g / n, np.median(gyro[still], axis=0), n


def calibrate_gyro_scale(t, gyro_proj, heading_deg, valid):
    """Signed deg/s per count, from total turning over long intervals.

    A closed lap turns through exactly 360 degrees, so integrating the gyro and
    dividing by the GPS heading change is both lag-free and insensitive to
    per-sample noise. This proved the most reliable of three estimators, giving
    3.40 counts/(deg/s) with sd 0.10 across four laps, cross-checked at 3.32 by
    the independent requirement that lateral acceleration equal speed times yaw
    rate. A windowed regression of yaw rate on gyro gives 7.1 and is biased
    HIGH - noise in the predictor attenuates the slope - so it is not used.

    Two things about the masking matter more than they look, because getting
    either wrong produced a ~2x scale error, which is enough to diverge the
    filter outright:

    1. Break runs only on a real TIME gap, never on index adjacency. Hampel
       rejects about 4% of samples scattered throughout, so requiring contiguous
       valid indices shattered the drive into 735 fragments of which 115 were
       usable, and the estimate came out 1.70. An isolated rejection is harmless
       here - the samples either side are good and the step across a 50 ms hole
       is accurate.
    2. The speed gate must be LOW. At 8 mph the cuts land inside the corners,
       which is where all the turning is, so the straights survive contributing
       heading noise with no gyro signal: 1.70 again. At 5 mph it still clips
       corners (2.84..3.25). At 3 mph the estimate is a stable 3.53 across every
       gap and span setting, matching the whole-lap figure.
    """
    m = valid & np.isfinite(gyro_proj) & np.isfinite(heading_deg)
    if m.sum() < 400:
        return None

    idx = np.where(m)[0]
    runs = np.split(idx, np.where(np.diff(t[idx]) > 0.5)[0] + 1)

    integ = 0.0
    turned = 0.0
    for r in runs:
        if len(r) < 40 or t[r[-1]] - t[r[0]] < 10.0:
            continue          # too short to average the heading noise down
        hu = np.degrees(np.unwrap(np.radians(heading_deg[r])))
        integ += float(np.sum(gyro_proj[r][:-1] * np.diff(t[r])))
        turned += float(hu[-1] - hu[0])
    if abs(integ) < 1e-6 or abs(turned) < 90.0:
        return None
    return turned / integ


def calibrate_mount_yaw(accel, up, gyro_yaw_dps, v, dvdt, valid):
    """Find forward and lateral in the horizontal plane.

    Two independent handles, both used because each alone has a degenerate case:
    lateral acceleration equals -v*omega (strong in corners, silent on a
    straight), and longitudinal equals dv/dt (strong under power or braking,
    silent at constant speed).
    """
    e1 = np.cross(up, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1)
    e2 = np.cross(up, e1)

    ah = np.c_[accel @ e1, accel @ e2] / ACCEL_LSB_PER_G * G0
    ah = ah - np.median(ah[valid], axis=0)

    omega = np.radians(gyro_yaw_dps)
    corner = valid & (np.abs(gyro_yaw_dps) > 10.0) & (np.abs(dvdt) < 1.0)
    straight = valid & (np.abs(gyro_yaw_dps) < 3.0) & (np.abs(dvdt) > 0.5)
    if corner.sum() < 50:
        return None

    def slope(x, y):
        return float(np.linalg.lstsq(x[:, None], y, rcond=None)[0][0])

    # Target slopes, and the signs are the whole game. Longitudinal: a_fwd must
    # equal +dv/dt. Lateral: the lateral axis points LEFT and `omega` here is
    # clockwise-positive, so a_left = -v*omega. Scoring the lateral target as +1
    # instead of -1 picks an axis ~180 degrees out - forward ends up pointing
    # backwards - and then no amount of bias estimation rescues the longitudinal
    # channel. That mistake showed up as a measured a_fwd-vs-dv/dt slope of 0.
    best = None
    for psi in np.arange(0.0, 360.0, 1.0):
        p = math.radians(psi)
        c, s = math.cos(p), math.sin(p)
        a_lat = ah[:, 0] * c + ah[:, 1] * s
        a_fwd = -ah[:, 0] * s + ah[:, 1] * c
        score = -abs(slope((v * omega)[corner], a_lat[corner]) + 1.0)
        if straight.sum() > 30:
            score -= abs(slope(dvdt[straight], a_fwd[straight]) - 1.0)
        if best is None or score > best[0]:
            best = (score, c, s)
    _, c, s = best
    lat = c * e1 + s * e2
    fwd = -s * e1 + c * e2
    if np.cross(fwd, lat) @ up < 0:
        # e1/e2 came out left-handed about `up`; flip the forward sense so the
        # triad is right-handed WITHOUT changing which way `lat` points relative
        # to `fwd`, which the sign conventions above depend on.
        fwd = -fwd
    return fwd, lat


# An IMU in a passenger car is within about 1.5 m of the centre of mass in any
# direction. A fit that lands outside that has not measured the arm, it has
# absorbed something else into it.
LEVER_MAX_M = 1.5
LEVER_BLOCKS = 8


def lever_design(W, ALP):
    """Lever-arm regressor blocks for the forward, lateral and vertical channels.

    Each row maps r = (r_x, r_y, r_z) to the EXTRA specific force the IMU reads
    because it is not at the CoM. W and ALP are (n,3) angular rate and angular
    acceleration in vehicle axes.
    """
    wx, wy, wz = W[:, 0], W[:, 1], W[:, 2]
    ax, ay, az = ALP[:, 0], ALP[:, 1], ALP[:, 2]
    Xf = np.c_[-(wy ** 2 + wz ** 2), -az + wx * wy, ay + wx * wz]
    Xl = np.c_[az + wx * wy, -(wx ** 2 + wz ** 2), -ax + wy * wz]
    Xu = np.c_[-ay + wx * wz, ax + wy * wz, -(wx ** 2 + wy ** 2)]
    return Xf, Xl, Xu


def calibrate_lever_arm(af, al, au, v, W, ALP, dvdt, valid, w_vert=0.2):
    """Least-squares fit of r = (r_x, r_y, r_z), with per-component 1-sigma.

    Three relations, stacked into one solve. The measured accelerations include
    the lever-arm term, so each is `truth = measured - X @ r`, which makes the
    regression target `truth - measured = -X @ r`. Mind that minus: fitting
    `+X` returns the arm negated, which an injection test catches immediately
    and nothing else does.

        forward   dv/dt - a_fwd  = -Xf @ r
        lateral  -v*wz  - a_lat  = -Xl @ r
        vertical    g   - a_up   = -Xu @ r

    The vertical channel is down-weighted (`w_vert`) because its "truth" is only
    g plus unknown road-induced vertical acceleration, where the horizontal
    channels have GPS behind them. It still helps: including it took sigma on
    r_z from 0.019 to 0.016 m.

    CHECK THE SIGMAS - and do not trust the analytic one. Well conditioned is
    not well determined: a planar fit of r_x and r_y alone was clean (condition
    number 1.0) and still only good to +-0.584 m, because gentle driving leaves
    wz^2 and alpha_z too small to measure against.

    Worse, the analytic sigma assumes white residuals and the residuals here are
    nothing of the kind - they are two seconds of smoothed GPS differentiation
    against a 20 Hz accelerometer, so neighbouring rows repeat the same model
    error. On TLM001_testbed_round2 the analytic sigma read (0.073, 0.072,
    0.051) m while the fit over eight equal blocks of the SAME log moved by
    (0.68, 0.73, 0.39) m: ten times its own claimed uncertainty. So the second
    returned value is an EMPIRICAL sigma from a block jackknife, which cannot be
    fooled that way, and `r` is zeroed outright when the fit is not supported.

    The underlying limit, measured rather than argued: a real r of 20-40 cm
    contributes about 0.05-0.09 m/s^2 of signal, and the residual floor on that
    log is 0.88 m/s^2. SNR 0.06. Nothing recovers a parameter from that, which
    is why the in-filter estimate ran to |r| = 4.5 m on the same data and why
    the estimate shrinks monotonically (3.7 -> 1.9 m) as the fit is restricted
    to the most dynamic samples. Take `r` from the bench instead and hold it
    fixed - see estimator.md section 7.

    Validated by injecting known arms of up to 2 m, including non-zero r_z, and
    recovering every one exactly, on both synthetic and real logs. The machinery
    is right; on gentle driving the information is simply absent.
    """
    sel = valid & (np.abs(W[:, 2]) > 0.05)
    if sel.sum() < 200:
        return np.zeros(3), np.full(3, np.inf)
    Xf, Xl, Xu = lever_design(W[sel], ALP[sel])
    yf = dvdt[sel] - af[sel]
    yl = -(v * W[:, 2])[sel] - al[sel]
    yu = G0 - au[sel]
    X = np.vstack([Xf, Xl, Xu * w_vert])
    y = np.concatenate([yf, yl, yu * w_vert])
    r, *_ = np.linalg.lstsq(X, -y, rcond=None)      # note the sign
    resid = -y - X @ r

    # Empirical uncertainty: refit over equal blocks of the log and take the
    # spread. A rigid arm bolted into a car cannot change between blocks, so any
    # spread IS the error, autocorrelation and model error included.
    idx = np.where(sel)[0]
    nblk = min(LEVER_BLOCKS, max(2, len(idx) // 400))
    parts = []
    for blk in np.array_split(idx, nblk):
        sub = np.zeros(len(valid), bool)
        sub[blk] = True
        Bf, Bl, Bu = lever_design(W[sub], ALP[sub])
        bb = np.vstack([Bf, Bl, Bu * w_vert])
        ty = np.concatenate([dvdt[sub] - af[sub],
                             -(v * W[:, 2])[sub] - al[sub],
                             (G0 - au[sub]) * w_vert])
        if len(ty) < 60:
            continue
        rk, *_ = np.linalg.lstsq(bb, -ty, rcond=None)
        parts.append(rk)
    sig = (np.std(parts, axis=0) if len(parts) >= 3
           else np.full(3, np.inf))

    # Reject rather than return a confident impossibility. An IMU in a car is
    # within ~1.5 m of the centre of mass; anything past that is the fit using
    # `r` as a knob to absorb model error, and a caller that only looks at the
    # value would never know.
    if not np.all(np.isfinite(r)) or np.linalg.norm(r) > LEVER_MAX_M:
        return np.zeros(3), np.full(3, np.inf)
    return r, sig


def calibrate(t, accel, gyro, speed_mph, heading_deg, valid, still=None):
    """Full calibration pass over a log. Returns a Calibration."""
    cal = Calibration()
    v = _interp_invalid(speed_mph * MPH_TO_MS, valid, t)

    if still is None:
        still = valid & (speed_mph < 1.0) & (t < t[0] + 90.0)
    st = calibrate_static(accel, gyro, still)
    if st is None:
        return cal
    cal.up, cal.gyro_bias, _ = st

    gproj = (gyro - cal.gyro_bias) @ cal.up
    # 3 mph, not 8: a higher gate cuts the corners out and halves the estimate.
    moving = valid & (speed_mph > 3.0)
    k = calibrate_gyro_scale(t, gproj, heading_deg, moving)
    if k is not None:
        cal.gyro_k = k

    # dv/dt from the cleaned speed, and smoothed: a raw 20 Hz Doppler derivative
    # is far too noisy to regress an accelerometer against.
    kern = np.ones(40) / 40.0
    dvdt = np.convolve(np.gradient(v, t), kern, "same")
    mnt = calibrate_mount_yaw(accel, cal.up, gproj * cal.gyro_k, v, dvdt, moving)
    if mnt is not None:
        cal.fwd, cal.lat = mnt
    cal.ok = True
    return cal


# --------------------------------------------------------------------- EKF
class Ekf6:
    """Loosely-coupled IMU/GPS filter: [N, E, v, psi, gyro_bias, accel_bias]."""

    def __init__(self, cal):
        self.cal = cal
        self.x = np.zeros(NX)
        self.P = np.diag([25.0, 25.0, 4.0, (30 * DEG) ** 2, 4.0, 0.25])
        # Process noise per second. Position gets a small but NONZERO term: with
        # it at zero, 20 Hz position updates drove P_NN down to 0.2 m^2 while
        # the filter was actually 10 m out, and an overconfident filter rejects
        # every fix and then cannot recover. Nothing else bounds P from below,
        # because unmodelled error (sideslip, mount flex, lag) is not in F.
        self.q = np.array([0.04, 0.04, 0.15 ** 2, (1.0 * DEG) ** 2,
                           0.02 ** 2, 1e-4])
        self.initialised = False
        self.n_gated = 0
        self.n_updates = 0
        self.n_consec_gated = 0
        self.n_diverged = 0
        # Consecutive POSITION fixes refused by the metric reject radius,
        # which is a different question from "did any update just pass".
        # `n_consec_gated` is cleared by `_update` on ANY accepted correction
        # and the speed update goes through the same function, so a healthy
        # Doppler clears the count after every refused position and the
        # lockout in `update_position` can never fire. Measured on TLM019:
        # the shared counter peaks at 20 against GATE_LOCKOUT = 25 over 47
        # minutes, n_diverged stays 0, and the filter dead-reckons 4,115 m
        # while parked without once re-anchoring. The car's firmware already
        # carries this separately as `fusePosGatedRun`, added after TLM002
        # left it 125 m out for 491 s with lap timing dead; this is that fix,
        # brought back to the reference implementation it was missing from.
        self.n_pos_gated = 0
        # Set by a caller that has decided the fused position is wrong on
        # evidence the filter cannot see - the firmware's lap engine sets it
        # when the fused position has disagreed with the receiver for long
        # enough. `n_pos_gated` cannot see that case at all, because a filter
        # can sit 125 m out while every fix still lands INSIDE the reject
        # radius, so its own counter never climbs.
        self.force_reinit = False
        # Smoothed angular rate and angular acceleration vectors, in vehicle
        # axes, for the lever-arm terms. All three axes, because the roll and
        # pitch terms are what carry r_z.
        self._w_lp = np.zeros(3)
        self._alpha_lp = np.zeros(3)

    # -- prediction ------------------------------------------------------
    def predict(self, dt, gyro_xyz, accel_xyz):
        if dt <= 0.0 or dt > 1.0:
            return
        x = self.x
        gf, gl, gu = self.cal.gyro_axes(gyro_xyz)
        w = (gu - x[I_BG]) * self.cal.gyro_k * DEG       # rad/s, clockwise +

        # Lever arm: move the accelerometer reading to the CoM. Smoothed,
        # because alpha needs a derivative of the gyro; raw alpha noise is
        # 0.107 rad/s^2 and a 0.25 s smoother cuts it to 0.031 against a p95
        # real signal of 0.469, roughly 15:1. Bias is removed only on the
        # vertical axis, which is the one the filter estimates.
        w_vec = np.array([gf, gl, gu - x[I_BG]]) * self.cal.gyro_k * DEG
        w_prev = self._w_lp.copy()
        self._w_lp += LEVER_LP * (w_vec - self._w_lp)
        self._alpha_lp += LEVER_LP * ((self._w_lp - w_prev) / dt
                                      - self._alpha_lp)
        af, _ = self.cal.accel_at_com(accel_xyz, self._w_lp, self._alpha_lp)

        a_long = af - x[I_BA]

        psi, v = x[I_PSI], x[I_V]
        cs, sn = math.cos(psi), math.sin(psi)
        x[I_N] += v * cs * dt
        x[I_E] += v * sn * dt
        x[I_V] = max(0.0, v + a_long * dt)
        x[I_PSI] = _wrap(psi + w * dt)

        F = np.eye(NX)
        F[I_N, I_V] = cs * dt
        F[I_N, I_PSI] = -v * sn * dt
        F[I_E, I_V] = sn * dt
        F[I_E, I_PSI] = v * cs * dt
        F[I_V, I_BA] = -dt
        F[I_PSI, I_BG] = -self.cal.gyro_k * DEG * dt

        self.P = F @ self.P @ F.T
        self.P[np.diag_indices(NX)] += self.q * dt

    # -- corrections -----------------------------------------------------
    def _update(self, H, r, R, dof):
        """Correction with innovation gating.

        A failing fix is down-weighted rather than trusted or silently dropped:
        its noise is inflated by the overshoot, so a mildly bad fix still
        contributes a little and a wildly bad one almost nothing.
        """
        H = np.atleast_2d(H)
        r = np.atleast_1d(r)
        R = np.atleast_2d(R)
        S = H @ self.P @ H.T + R
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False
        nis = float(r @ Si @ r)
        gate = CHI2_99[dof]
        if nis > gate:
            self.n_gated += 1
            self.n_consec_gated += 1
            # Never let the gate lock the filter out. If it keeps rejecting, the
            # filter - not the GPS - is probably what is wrong, and refusing the
            # fixes that would pull it back is how a diverged filter stays
            # diverged. An earlier version did exactly that: a 2x calibration
            # error sent it to a 65 m residual with 41% of updates rejected and
            # it never recovered. Past the limit, reopen the covariance.
            if self.n_consec_gated > GATE_LOCKOUT:
                # Reopen, but to a FIXED size rather than a multiple of the
                # current P. Proportional growth has no fixed point and simply
                # runs away once it starts.
                self.P[np.diag_indices(NX)] = np.maximum(np.diag(self.P),
                                                         P_REOPEN)
                self.n_consec_gated = 0
                self.n_diverged += 1
            else:
                R = R * (nis / gate)
            S = H @ self.P @ H.T + R
            Si = np.linalg.inv(S)
        else:
            self.n_consec_gated = 0
        K = self.P @ H.T @ Si
        self.x = self.x + K @ r
        self.x[I_PSI] = _wrap(self.x[I_PSI])
        A = np.eye(NX) - K @ H
        # Joseph form: stays symmetric positive-definite over long runs, which
        # the short form does not.
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.n_updates += 1
        return True

    def update_position(self, n_gps, e_gps, sigma=0.3, reject_m=REJECT_POS_M):
        """Position fix, compared at the epoch it actually describes.

        The fix describes where the car was `gps_lag` ago, so it is compared
        against the state propagated BACK to that epoch.

        The shift is treated as DETERMINISTIC, with its uncertainty folded into
        R, rather than differentiated into the Jacobian. Doing the latter looks
        more rigorous and is actively harmful here: it opens a path for ordinary
        GPS position noise to swing heading and speed, and it took the p95
        position residual from 20 m to 153 m with the filter diverging outright
        three times in one log. Properly handling a lagged measurement means
        retrodicting over a stored state history, which a Cortex-M3 at 40 Hz
        cannot afford; this is the cheap approximation that stays stable, and at
        0.22 s and 7 m/s the shift is only ~1.5 m anyway.
        """
        # A filter this far gone is not going to be argued back by a gated
        # correction: at 180 m out, even a reopened covariance cannot make the
        # innovation pass, so it would stay lost for the rest of the session.
        # Take the fix as truth and start again from it. Position is the one
        # measurement where this is safe, because it is absolute.
        #
        # On `n_pos_gated` and NOT `n_consec_gated`: this is the one recovery
        # that can rescue a filter which has drifted past the reject radius,
        # and a counter the speed update also clears cannot carry it. See
        # __init__.
        if self.n_pos_gated > GATE_LOCKOUT or self.force_reinit:
            self.x[I_N], self.x[I_E] = n_gps, e_gps
            self.P[np.diag_indices(NX)] = P_REOPEN
            self.n_consec_gated = 0
            self.n_pos_gated = 0
            self.force_reinit = False
            self.n_diverged += 1
            return True

        lag = self.cal.gps_lag
        v, psi = self.x[I_V], self.x[I_PSI]
        cs, sn = math.cos(psi), math.sin(psi)
        H = np.zeros((2, NX))
        H[0, I_N] = 1.0
        H[1, I_E] = 1.0
        r = np.array([n_gps - (self.x[I_N] - v * cs * lag),
                      e_gps - (self.x[I_E] - v * sn * lag)])
        # No R inflation from P here. An earlier version added the shift's own
        # uncertainty as (sigma_v * lag)^2, which is both negligible (0.07 m at
        # sigma_v = 0.3 m/s) and actively dangerous: deriving R from P closes a
        # positive feedback loop - P grows, R grows, the update is ignored, P
        # grows further - and the covariance reopening below feeds it. That took
        # the median position residual from 7 m to 182 m.
        if math.hypot(r[0], r[1]) > reject_m:
            self.n_gated += 1
            self.n_consec_gated += 1
            self.n_pos_gated += 1        # only a POSITION fix clears this
            return False
        ok = self._update(H, r, np.diag([sigma ** 2, sigma ** 2]), 2)
        if ok:
            self.n_pos_gated = 0         # a position fix was actually used
        return ok

    def update_speed(self, v_gps, sigma=0.1, reject_ms=REJECT_SPD_MS):
        """Doppler speed, with the sanity test in m/s rather than in sigmas.

        This used to drop any update past 25x the chi-square gate, which sounds
        prudent and is not: a speed state only 1.4 m/s out already exceeds that
        against a 0.1 m/s sigma, so the measurement that would pull it back is
        the one thrown away, and nothing else can - the lockout recovery in
        `update_position` re-initialises position only. Reproduced on the bench
        as a fused speed of 4.4 mph on a stationary car with the gated count
        climbing without bound. Spliced NMEA reaches 3.4 million mph, so a
        physical bound still rejects everything it has to.
        """
        r = v_gps - self.x[I_V]
        if abs(r) > reject_ms:
            self.n_gated += 1
            return False
        H = np.zeros((1, NX))
        H[0, I_V] = 1.0
        return self._update(H, np.array([r]), np.array([[sigma ** 2]]), 1)

    def update_zero_speed(self, sigma=0.02):
        """The car is demonstrably stationary, so its speed is zero. Say so.

        This is not a refinement, it is the difference between working and
        not. GPS updates are applied only when the fix MOVES, and the receiver
        repeats its last coordinate while parked - so the fix stops changing
        at the exact moment the car does. Measured on TLM019: 0.39% of parked
        samples carry a new coordinate against ~49% moving, and in the worst
        stretch 27 fixes arrive in the first 22 s and then nothing at all for
        589 s. From there the filter runs open-loop on the accelerometer, and
        +0.019 m/s^2 of residual longitudinal bias - 2 mg, which is what is
        LEFT after the boot still-window trim removed 0.0987 - integrates to
        0.019*589 = 11.2 m/s and 0.5*0.019*589^2 = 3.3 km. The filter actually
        reached 12.18 m/s and 4,112 m, so the arithmetic is the whole story:
        nothing here is unstable, it is a 2 mg bias with nothing to stop it.

        A stationary car is the one moment the speed is known exactly and for
        free, and because F couples v to the bias state (F[I_V, I_BA] = -dt)
        repeated zero-speed updates also make that bias OBSERVABLE rather than
        merely suppressing its effect - which is why this removes the drift
        instead of pausing it.

        There is deliberately no reject bound, unlike `update_speed`. The
        measurement is exactly zero by assertion, so its innovation is purely
        the state error, and refusing a large one would throw away the only
        thing that can correct it - the same mistake `update_speed` documents.

        Deciding stillness is the CALLER's job, as it is for the 24-state,
        because it takes more than one sample: zero Doppler alone is not
        enough, since a torn I2C read reads as a large specific-force
        excursion while the Doppler still says zero, so the magnitude must
        also be STEADY over a window. `boot_cal.stationary_mask` is that test.
        The GUI applies it non-causally over a whole log; a firmware port
        needs a causal running variance instead, which is the only part of
        this that does not transfer as written.
        """
        H = np.zeros((1, NX))
        H[0, I_V] = 1.0
        return self._update(H, np.array([-self.x[I_V]]),
                            np.array([[sigma ** 2]]), 1)

    def update_course(self, course_deg, sigma_deg=5.0):
        # 5 degrees, not 12. Loosening this to cut the gate rate also gave up
        # the lap-distance gain (spread went from 1.36 m back to 1.71 m against
        # 1.73 m raw), and repeatable lap distance is the point of the exercise.
        if self.x[I_V] < MIN_SPEED_FOR_COURSE:
            return False
        H = np.zeros((1, NX))
        H[0, I_PSI] = 1.0
        r = np.array([_wrap(math.radians(course_deg) - self.x[I_PSI])])
        return self._update(H, r, np.array([[(sigma_deg * DEG) ** 2]]), 1)

    def lateral_residual(self, gyro_xyz, accel_xyz):
        """|a_lat + v*omega| in m/s^2 - a consistency check, not a measurement.

        Accelerometer and gyro are independent sensors, so a large value means
        one of them is lying on this sample, with no GPS involved at all. That
        makes it a useful IMU validity test. It is too coarse (~17% systematic)
        to drive a state, which is what removing roll and accel scale was about.
        """
        _, _, gu = self.cal.gyro_axes(gyro_xyz)
        w = (gu - self.x[I_BG]) * self.cal.gyro_k * DEG
        _, al = self.cal.accel_at_com(accel_xyz, self._w_lp, self._alpha_lp)
        return abs(al + self.x[I_V] * w)

    # -- bootstrap -------------------------------------------------------
    def init_from_gps(self, n, e, v, course_deg):
        self.x[I_N], self.x[I_E], self.x[I_V] = n, e, v
        self.x[I_PSI] = math.radians(course_deg)
        self.initialised = True


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ll_to_ne(lat, lon, lat0, lon0):
    """Local tangent-plane metres. Same formula as the firmware's lineGeometry."""
    phi = math.radians(lat0)
    m_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return (np.asarray(lat) - lat0) * m_lat, (np.asarray(lon) - lon0) * m_lon
