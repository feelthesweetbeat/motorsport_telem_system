# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Estimate the mounting triad (forward / left / up) from a log, as the car can.

The unit gets remounted between sessions, so a triad uploaded once is wrong the
next time out - at Chuckwalla `CAL UP` was **61.2 degrees** stale, gravity leaked
-5.5 m/s^2 into "forward", and the fused longitudinal acceleration ended up
uncorrelated with the real thing (r = -0.033). That took the speed state to
23,817 mph and the lap engine never saw a start/finish crossing. So the triad
has to be measured every boot, from the car's own sensors.

UP, from the stationary period
------------------------------
At rest the accelerometer measures specific force `f = -g_vec`, which points
UP. Average it over the no-motion window and normalise. Nothing else is needed,
and by construction gravity then leaks ZERO into forward and lateral at the
parked attitude - which is the whole failure this removes.

FORWARD, from motion
--------------------
Once UP is known, forward is one angle `phi` in the horizontal plane. A vehicle
gives two independent constraints on it, and a race track gives both in
abundance:

    a_horiz = (dv/dt) * F  +  (v * omega_up) * L,      L = UP x F   (left)

the first from braking and accelerating, the second from cornering - for a left
turn (omega_up > 0, right-handed about up) the centripetal acceleration points
left. Writing `F = cos(phi) e1 + sin(phi) e2` in any orthonormal basis of the
plane, and using `UP x e2 = -e1`, both collapse into one complex equation:

    w = z * exp(i phi),    z = (dv/dt) + i (v omega_up)
                           w = (a_horiz . e1) + i (a_horiz . e2)

so the least-squares answer is closed form and uses every sample of both kinds:

    exp(i phi) = sum(conj(z) w) / sum(|z|^2)

REVERSE FALLS OUT FOR FREE. Doppler speed is unsigned, so driving backwards
flips the sign of both constraints: those samples satisfy `w = -z exp(i phi)`
and vote for `phi + 180`. They do not bias the answer, they only dilute it, so
as long as the car spends most of its time going forwards the sum points the
right way - and the fraction voting each way is reported, which is the
diagnostic for "did we get the direction right at all".
"""

import numpy as np

G0 = 9.80665


def _basis(up):
    """Two orthonormal vectors spanning the plane perpendicular to `up`."""
    up = np.asarray(up, float)
    up = up / np.linalg.norm(up)
    seed = np.array([1.0, 0.0, 0.0])
    if abs(seed @ up) > 0.9:
        seed = np.array([0.0, 1.0, 0.0])
    e1 = seed - up * (up @ seed)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)
    return up, e1, e2


def up_from_still(accel_ms2):
    """UP in body axes from stationary specific force. `accel_ms2` is (n,3)."""
    a = np.asarray(accel_ms2, float)
    m = a.mean(axis=0) if a.ndim > 1 else a
    n = np.linalg.norm(m)
    if n <= 0:
        raise ValueError("no gravity vector")
    return m / n, float(n)


def forward_from_motion(accel_ms2, omega_rads, speed_ms, t, up,
                        min_speed=4.5, max_abs_dv=8.0, min_signal=0.5,
                        dv_window=0.5):
    """Forward direction in body axes, from longitudinal and lateral motion.

    `accel_ms2` (n,3) specific force in body axes, `omega_rads` (n,3) angular
    rate in body axes, `speed_ms` (n,) Doppler ground speed, `t` (n,) seconds.

    `min_signal` is the |z| floor in m/s^2 below which a sample carries no
    information about phi and is dropped - cruising in a straight line says
    nothing about which way forward is.

    Returns a dict with `fwd`, `left`, the share of samples voting forward, and
    the residual.
    """
    a = np.asarray(accel_ms2, float)
    w3 = np.asarray(omega_rads, float)
    v = np.asarray(speed_ms, float)
    t = np.asarray(t, float)
    up, e1, e2 = _basis(up)

    # Inertial acceleration in body axes: remove the gravity term, which at this
    # attitude is exactly g along UP. This assumes the body stays near the
    # attitude it was parked at - the same assumption the filter already makes,
    # and good to a few percent for pitch and roll on a car.
    a_in = a - np.outer(np.ones(len(a)), up * G0)
    a_h = a_in - np.outer(a_in @ up, up)

    # Longitudinal constraint from the Doppler speed, differentiated over a
    # window rather than sample to sample: a 40 Hz difference of a 0.01 m/s
    # quantised speed is almost pure noise.
    k = max(3, int(round(dv_window / np.median(np.diff(t)))) | 1)
    vs = np.convolve(np.nan_to_num(v), np.ones(k) / k, mode="same")
    dv = np.gradient(vs, t)

    # Lateral constraint from cornering.
    om_up = w3 @ up
    A = dv
    B = v * om_up

    ok = (np.isfinite(A) & np.isfinite(B) & np.isfinite(v) & (v > min_speed)
          & np.isfinite(a_h).all(axis=1) & (np.abs(A) < max_abs_dv))
    z = A + 1j * B
    ok &= np.abs(z) > min_signal
    if ok.sum() < 200:
        raise ValueError("only %d usable samples for the forward estimate"
                         % ok.sum())

    wz = (a_h[ok] @ e1) + 1j * (a_h[ok] @ e2)
    zz = z[ok]
    num = np.sum(np.conj(zz) * wz)
    den = np.sum(np.abs(zz) ** 2)
    if den <= 0:
        raise ValueError("degenerate: no motion signal")
    ph = num / den
    phi = float(np.angle(ph))
    fwd = np.cos(phi) * e1 + np.sin(phi) * e2
    left = np.cross(up, fwd)

    # Which way each sample voted, weighted by how much it knew.
    proj = np.real(np.conj(zz) * wz * np.exp(-1j * phi))
    wgt = np.abs(zz) ** 2
    fwd_share = float(wgt[proj > 0].sum() / wgt.sum())
    # Residual: how much of a_horiz the model fails to explain.
    pred = zz * np.exp(1j * phi)
    resid = float(np.sqrt(np.mean(np.abs(wz - pred) ** 2)))
    scale = float(np.abs(ph))
    return dict(fwd=fwd, left=left, up=up, phi_deg=np.degrees(phi),
                forward_share=fwd_share, resid_ms2=resid,
                gain=scale, n=int(ok.sum()))


def estimate(accel_ms2, omega_rads, speed_ms, t, still, **kw):
    """The whole boot sequence: UP from the still window, forward from motion."""
    up, g_meas = up_from_still(np.asarray(accel_ms2)[still])
    out = forward_from_motion(accel_ms2, omega_rads, speed_ms, t, up, **kw)
    out["g_meas"] = g_meas
    out["g_error_frac"] = g_meas / G0 - 1.0
    return out


def check(accel_ms2, omega_rads, speed_ms, t, triad, min_speed=4.5):
    """Does the triad explain the motion? The test that caught the stale one.

    Returns the correlation of the triad's longitudinal acceleration with
    d(Doppler)/dt, and of its lateral acceleration with v*omega_up. A good triad
    gives both near 1; Chuckwalla's stale one gave -0.03 on the first.
    """
    fwd, left, up = triad["fwd"], triad["left"], triad["up"]
    a = np.asarray(accel_ms2, float)
    v = np.asarray(speed_ms, float)
    t = np.asarray(t, float)
    a_in = a - np.outer(np.ones(len(a)), up * G0)
    k = max(3, int(round(0.5 / np.median(np.diff(t)))) | 1)
    dv = np.gradient(np.convolve(np.nan_to_num(v), np.ones(k) / k,
                                 mode="same"), t)
    om_up = np.asarray(omega_rads, float) @ up
    m = (np.isfinite(dv) & np.isfinite(v) & (v > min_speed)
         & np.isfinite(a_in).all(axis=1) & (np.abs(dv) < 8.0))
    along = a_in[m] @ fwd
    alat = a_in[m] @ left
    return dict(r_long=float(np.corrcoef(along, dv[m])[0, 1]),
                r_lat=float(np.corrcoef(alat, (v * om_up)[m])[0, 1]),
                slope_long=float(np.polyfit(dv[m], along, 1)[0]),
                slope_lat=float(np.polyfit((v * om_up)[m], alat, 1)[0]),
                bias_long=float(np.mean(along - dv[m])), n=int(m.sum()))


def joint_triad(accel_ms2, omega_rads, speed_ms, t, up0, g_meas=G0,
                iters=4, min_speed=4.5, max_abs_dv=8.0, dv_window=0.5):
    """The FULL triad from driving, including UP - so a sloped parking spot
    cannot poison it.

    `up_from_still()` measures GRAVITY, which is only the car's up if the car
    was level. On a slope of theta the two differ by theta, and because the
    triad is fixed in the body while gravity is not, driving onto level ground
    then leaks `g sin(theta)` into forward and lateral. That is the Chuckwalla
    failure again, scaled: 3 degrees of slope already exceeds the 0.37 m/s^2
    that started the TLM019 runaway, and 5 degrees crosses the 20 m/s speed gate
    in 23 seconds. Slope is UNOBSERVABLE while parked - gravity is gravity, and
    there is no chassis reference - so it has to come out of the motion.

    The same model that gives forward also gives up, if written in full:

        f = (dv/dt) fwd  +  (v omega_up) lat  +  g up

    which is LINEAR in the triad matrix `X = [fwd lat up]` for known
    coefficients `c = (dv/dt, v omega_up, g)`:

        f = X c    ->    X = (sum f c^T)(sum c c^T)^-1

    Two 3x3 accumulators and one small solve. The third coefficient being the
    CONSTANT g is what makes up observable: it is the only part of the measured
    specific force that does not vary with the driving, so least squares
    attributes the DC component to it - and the DC component of the real
    horizontal acceleration is already accounted for by the first two terms,
    which is what a plain average of `f` could not do (a circuit turns mostly
    one way, so its mean lateral acceleration is large and one-sided).

    `omega_up` needs `up`, so this iterates from `up0`. It converges in two or
    three passes because up0 is already good to the slope angle.

    X is then orthonormalised by Gram-Schmidt from up, which is the best
    measured of the three - it carries the constant coefficient.
    """
    a = np.asarray(accel_ms2, float)
    w3 = np.asarray(omega_rads, float)
    v = np.asarray(speed_ms, float)
    t = np.asarray(t, float)
    up = np.asarray(up0, float) / np.linalg.norm(up0)

    k = max(3, int(round(dv_window / np.median(np.diff(t)))) | 1)
    vs = np.convolve(np.nan_to_num(v), np.ones(k) / k, mode="same")
    dv = np.gradient(vs, t)

    hist = []
    for _ in range(iters):
        om_up = w3 @ up
        C = np.c_[dv, v * om_up, np.full(len(v), g_meas)]
        ok = (np.isfinite(C).all(axis=1) & np.isfinite(a).all(axis=1)
              & np.isfinite(v) & (v > min_speed) & (np.abs(dv) < max_abs_dv))
        if ok.sum() < 200:
            raise ValueError("only %d usable samples" % ok.sum())
        Cc = C[ok]
        Fc = a[ok]
        M = Fc.T @ Cc                      # sum f c^T
        N = Cc.T @ Cc                      # sum c c^T
        X = M @ np.linalg.inv(N)
        # Gram-Schmidt from up, which the constant coefficient pins best.
        up_n = X[:, 2] / np.linalg.norm(X[:, 2])
        fwd = X[:, 0] - up_n * (up_n @ X[:, 0])
        fwd /= np.linalg.norm(fwd)
        left = np.cross(up_n, fwd)
        hist.append(np.degrees(np.arccos(
            np.clip(abs(up_n @ up), -1.0, 1.0))))
        up = up_n
    resid = Fc - Cc @ X.T
    return dict(fwd=fwd, left=left, up=up, n=int(ok.sum()),
                cond=float(np.linalg.cond(N)),
                resid_ms2=float(np.sqrt(np.mean(np.sum(resid ** 2, axis=1)))),
                up_steps_deg=hist, g_used=g_meas,
                # X[:,2] multiplies the CONSTANT g, so it should come out a UNIT
                # vector - checking it against g_meas instead is how this read
                # 0.102 on every log and looked like a conditioning problem.
                up_norm=float(np.linalg.norm(X[:, 2])),
                # |fwd column| is the confidence: 1 when every sample agrees
                # that forward is forward, lower when reverse samples dilute it,
                # exactly like the vote margin in forward_from_motion.
                fwd_gain=float(np.linalg.norm(X[:, 0])),
                lat_gain=float(np.linalg.norm(X[:, 1])), X=X)
