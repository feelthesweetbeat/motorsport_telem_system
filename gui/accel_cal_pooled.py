# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Accelerometer calibration pooled over every still region in every log.

`accel_cal.py` fits the six deliberately-held faces of TLM002. This pools those
with every STILL RUN the turntable logs contain - the box sat motionless before
and after each spin, usually several times per orientation - which costs no new
recording at all.

WHAT POOLING CAN AND CANNOT BUY

It buys attitudes and samples, so the per-axis scale and bias get better
determined and get re-measured across sessions weeks apart.

It does NOT automatically buy the CROSS terms, and the reason is geometric. An
ellipsoid fit determines the xy, xz and yz terms of the quadric from the
products of the components, and at an axis-aligned attitude like (0, 0, 1) every
one of those products is zero. Six faces are therefore exactly degenerate for
the cross terms however many samples they hold, which is why TLM002 could not
resolve them. Only OBLIQUE attitudes - the box up on a corner or an edge - carry
the products, and the leverage goes as the product itself: a 3 degree tilt gives
0.0027 and a 45 degree one gives 0.5, nearly 200x more.

So this module reports the conditioning of the cross-term block separately from
the rest, and refuses to hand back cross terms the attitudes cannot support.
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import turntable as tt
import turntable_log as tl

G0 = 9.80665


def still_means(paths, min_s=tl.MIN_STILL_S):
    """Mean accelerometer counts over every still run in every log."""
    out = []
    for p in paths:
        base = os.path.basename(p)
        t, A, G = tl.load(p)
        hz = len(t) / max(t[-1] - t[0], 1e-9)
        still, _holds, _sw = tl.segment(t, A, G, hz)
        for j0, j1 in still:
            if t[j1 - 1] - t[j0] < min_s:
                continue
            out.append(dict(file=base, t0=t[j0] - t[0], secs=t[j1 - 1] - t[j0],
                            accel=A[j0:j1].mean(axis=0), n=j1 - j0,
                            accel_sd=A[j0:j1].std(axis=0)))
    return out


def coverage(points, b_a=None, T_a=None):
    """How well the attitudes span the sphere, and the cross-term leverage.

    Returns (eigenvalues of the second moment, cross-leverage per term). The
    second moment of the unit vectors is (1/3)I for isotropic coverage. The
    cross leverage is the RMS of the relevant component product, which is what
    the quadric's off-diagonal columns are built from.
    """
    P = np.asarray(points, float)
    if b_a is not None:
        P = P - b_a
    if T_a is not None:
        P = (T_a @ P.T).T
    U = P / np.linalg.norm(P, axis=1)[:, None]
    ev = np.linalg.eigvalsh(U.T @ U / len(U))
    lev = dict(xy=float(np.sqrt((U[:, 0] * U[:, 1]) ** 2).mean()),
               xz=float(np.sqrt((U[:, 0] * U[:, 2]) ** 2).mean()),
               yz=float(np.sqrt((U[:, 1] * U[:, 2]) ** 2).mean()))
    return ev, lev, U


def fit_diagonal(points, iters=40):
    """Per-axis scale and bias only, by requiring |a| = g in every attitude.

    The diagonal problem is well posed from axis-aligned faces, unlike the cross
    terms: gravity along +i and -i pins scale and bias on axis i directly.
    Solved by iterating the linearised normal condition, which converges in a
    few passes from the datasheet starting point.
    """
    P = np.asarray(points, float)
    s = np.full(3, G0 / 8192.0)          # m/s^2 per count, datasheet start
    b = np.zeros(3)
    for _ in range(iters):
        # residual r_k = |S(p_k - b)| - g, linearised in (s, b)
        d = P - b
        v = d * s
        n = np.linalg.norm(v, axis=1)
        r = n - G0
        J = np.zeros((len(P), 6))
        J[:, 0:3] = (v * d) / n[:, None]            # d|v|/ds
        J[:, 3:6] = -(v * s) / n[:, None]           # d|v|/db
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        s = s + step[:3]
        b = b + step[3:]
        if np.max(np.abs(step[:3] / s)) < 1e-12:
            break
    d = P - b
    resid = np.linalg.norm(d * s, axis=1) - G0
    return dict(T_a=np.diag(s), b_a=b, lsb_per_g=G0 / s,
                resid_ms2=resid, sigma_ms2=float(resid.std()),
                n_points=len(P), from_firmware=False)


if __name__ == "__main__":
    import glob

    root = "sample_logs/"
    tpaths = sorted(glob.glob(root + "TLM*turntable*.CSV"))
    runs = still_means(tpaths)
    print("%d turntable logs -> %d still runs >= %.0f s"
          % (len(tpaths), len(runs), tl.MIN_STILL_S))
    tot = sum(r["n"] for r in runs)
    print("  %d stationary samples, %.0f s total"
          % (tot, sum(r["secs"] for r in runs)))

    # TLM002's deliberately-held faces, as single means per face, via the same
    # still-run machinery so the gate is identical.
    acc_log = root + "TLM002_accel_cal.CSV"
    faces = still_means([acc_log]) if os.path.exists(acc_log) else []
    print("  plus %d still runs from %s" % (len(faces), os.path.basename(acc_log)))

    allruns = runs + faces
    P = np.array([r["accel"] for r in allruns])
    fw = tt.accel_cal_known()

    print()
    print("ATTITUDE COVERAGE (%d attitudes)" % len(P))
    ev, lev, U = coverage(P, fw["b_a"], fw["T_a"])
    print("  second-moment eigenvalues %s   (1/3 each = isotropic)"
          % np.round(ev, 4))
    print("  cross-term leverage: xy %.4f  xz %.4f  yz %.4f"
          % (lev["xy"], lev["xz"], lev["yz"]))
    print("  an oblique corner attitude would give ~0.5; axis-aligned gives 0")
    k = int(np.argmax([lev["xy"], lev["xz"], lev["yz"]]))
    print("  best is %s at %.4f -> %s"
          % (["xy", "xz", "yz"][k], max(lev.values()),
             "enough for cross terms" if max(lev.values()) > 0.15
             else "NOT enough; the cross terms stay unresolved"))
    print()
    print("  most oblique attitudes present:")
    obl = np.argsort(-np.min(np.abs(U), axis=1))[:5]
    for i in obl:
        print("    %-34s u=[%+.3f %+.3f %+.3f]  %4.1f deg off the nearest axis"
              % (allruns[i]["file"][:34], U[i, 0], U[i, 1], U[i, 2],
                 np.degrees(np.arccos(min(1.0, np.max(np.abs(U[i])))))))

    print()
    print("DIAGONAL FIT over all %d attitudes" % len(P))
    fit = fit_diagonal(P)
    print("  counts per g : %s" % np.round(fit["lsb_per_g"], 1))
    print("  bias, counts : %s" % np.round(fit["b_a"], 2))
    print("  |a| residual : %.4f m/s^2 (%.5f g)"
          % (fit["sigma_ms2"], fit["sigma_ms2"] / G0))
    print()
    print("  compiled in  : %s   bias %s"
          % (np.round(fw["lsb_per_g"], 1), np.round(fw["b_a"], 2)))
    print("  difference   : %s counts/g (%s %%)"
          % (np.round(fit["lsb_per_g"] - fw["lsb_per_g"], 1),
             np.round(100 * (fit["lsb_per_g"] / fw["lsb_per_g"] - 1), 3)))
    print("               : %s counts of bias"
          % np.round(fit["b_a"] - fw["b_a"], 1))

    # How well does each calibration explain the pooled attitudes?
    print()
    print("CHECK: |a| over all %d attitudes, which should be 1 g" % len(P))
    for nm, c in (("compiled (TLM002 six faces)", fw), ("pooled fit", fit)):
        n = np.array([np.linalg.norm(c["T_a"] @ (p - c["b_a"])) for p in P])
        print("  %-28s mean %.5f g, sd %.5f, worst %.5f"
              % (nm, n.mean() / G0, n.std() / G0,
                 np.max(np.abs(n / G0 - 1.0))))
    dsn = np.array([np.linalg.norm(p) / 8192.0 for p in P])
    print("  %-28s mean %.5f g, sd %.5f"
          % ("datasheet 8192, no bias", dsn.mean(), dsn.std()))
