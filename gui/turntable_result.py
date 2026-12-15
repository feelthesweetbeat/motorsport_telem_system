# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Turn a turntable fit into the CAL lines the car wants, with the honest split.

Not everything a 12-parameter fit returns is supported by the data. This decides
what to upload, by jackknifing over the orientations and keeping only the terms
that survive it:

  * the per-axis SCALE, which on the 33 1/3 RPM set is determined to 0.009 to
    0.038 counts/(deg/s) and whose 0.62% axis-to-axis spread is 10x its own
    uncertainty - a single scalar provably cannot represent that, so this is the
    main prize;
  * the BIAS, measured directly from the still runs rather than fitted;
  * the CROSS-AXIS terms, only where the jackknife resolves them. The floor is
    the platter tilt: a 0.577 degree tilt limits how well any rotation axis is
    known, so coupling below about that level is not distinguishable from it.

`CAL MG` wants `M_g_inv` - counts to rad/s - not `M_g`, which this module
returns in the firmware's own convention so nothing has to be inverted by hand.
"""

import sys

import numpy as np

import turntable as tt


def jackknife(orients, accel_cal=None, fix_bias=None):
    """Leave-one-orientation-out standard errors for every element of M_g."""
    if accel_cal is None:
        accel_cal = tt.accel_cal_known()
    full = tt.fit_gyro(orients, accel_cal=accel_cal, fix_bias=fix_bias)
    subs = []
    for i in range(len(orients)):
        sub = [o for j, o in enumerate(orients) if j != i]
        try:
            subs.append(tt.fit_gyro(sub, accel_cal=accel_cal,
                                    fix_bias=fix_bias))
        except ValueError:
            continue
    n = len(subs)
    if n < 3:
        raise ValueError("only %d leave-one-out fits succeeded" % n)
    Ms = np.array([s["M_g"] for s in subs])
    se = np.sqrt((n - 1) / n * ((Ms - Ms.mean(axis=0)) ** 2).sum(axis=0))
    cpd = np.array([s["counts_per_dps"] for s in subs])
    cse = np.sqrt((n - 1) / n * ((cpd - cpd.mean(axis=0)) ** 2).sum(axis=0))
    return full, se, cse, n


def recommend(orients, b_still, accel_cal=None, t_keep=3.0,
              tilt_floor_deg=None, floor_margin=1.5):
    """What to upload: M_g with unresolved cross terms zeroed, and b_g.

    `t_keep` is how many jackknife standard errors a cross term must clear.

    `tilt_floor_deg` is the more important of the two tests. The jackknife only
    sees what changes when an orientation is dropped, and a platter tilt present
    in EVERY orientation does not change - so the jackknife is blind to it. It
    is doubly optimistic on the cross terms because each column of M_g is
    constrained by only the two orientations about that axis: dropping either of
    the other four barely moves it, four of the six replicates agree closely,
    and the standard error comes out far too small. The XZ term on the 33 1/3
    set reported t=43 on an 0.028% standard error for exactly that reason.

    So a coupling must also exceed `floor_margin` times `tan(tilt)` - the
    coupling a tilt of that size could manufacture on its own. With a 0.577
    degree tilt that threshold is 1.5%, and nothing in the 33 1/3 set clears it.
    That is the correct answer for that data, not a failure: two platter speeds
    in the same orientation remove the tilt from the axis entirely
    (`axis_from_two_speeds`, 0.011 degrees against a 2 degree tilt) and are what
    makes the cross terms measurable at all.
    """
    if accel_cal is None:
        accel_cal = tt.accel_cal_known()
    full, se, cse, n = jackknife(orients, accel_cal, fix_bias=b_still)
    M = full["M_g"].copy()

    # Replace the fitted diagonal with the MODEL-FREE sign-pair scale. The
    # twelve-parameter fit's diagonal is only as good as its rotation axes, and
    # on the 45 RPM log those came from 0.7-revolution ramps the gravity cone
    # had not averaged out: it put the X scale at 65.29 against the pair-based
    # 65.62, and the pair-based one is right - it needs no axis at all.
    pairs = tt.scale_from_sign_pairs(orients, b_still, accel_cal)
    pair_diag = {}
    for k, ax in enumerate("XYZ"):
        e = pairs.get(ax)
        if e is None or e["n"] < 2:
            continue
        want = e["counts_per_dps"] * 180.0 / np.pi
        pair_diag[ax] = e
        col = M[:, k] * (want / np.linalg.norm(M[:, k]))
        M[:, k] = col
    keep = np.eye(3, dtype=bool)
    notes = []
    floor = (None if tilt_floor_deg is None
             else floor_margin * np.tan(np.deg2rad(tilt_floor_deg)))
    for c in range(3):
        d = M[c, c]
        for r in range(3):
            if r == c:
                continue
            v, s = M[r, c], se[r, c]
            t = abs(v) / max(s, 1e-12)
            frac = abs(v / d)
            why = None
            if t < t_keep:
                why = "t=%.1f below %.1f" % (t, t_keep)
            elif floor is not None and frac < floor:
                why = ("%.3f%% is below the %.3f%% floor set by the "
                       "%.3f deg platter tilt" % (100 * frac, 100 * floor,
                                                  tilt_floor_deg))
            if why:
                notes.append("%s%s coupling %+.3f%% dropped: %s"
                             % ("XYZ"[r], "XYZ"[c], 100 * v / d, why))
                M[r, c] = 0.0
            else:
                keep[r, c] = True
                notes.append("%s%s coupling %+.3f%% +-%.3f%% KEPT (t=%.1f)"
                             % ("XYZ"[r], "XYZ"[c], 100 * v / d,
                                100 * s / d, t))
    return dict(M_g=M, M_g_full=full["M_g"], M_g_inv=np.linalg.inv(M),
                pairs=pair_diag,
                b_g=np.asarray(b_still, float), se=se, cse=cse,
                counts_per_dps=full["counts_per_dps"], kept=keep,
                notes=notes, n_jack=n, fit=full)


def cal_lines(rec):
    """The exact serial lines to send, in the firmware's counts -> SI convention."""
    mg = rec["M_g_inv"].reshape(9)
    bg = rec["b_g"]
    return ["CAL MG " + " ".join("%.12f" % v for v in mg),
            "CAL BG " + " ".join("%.5f" % v for v in bg),
            "CAL SAVE",
            "CAL?"]


if __name__ == "__main__":
    import glob

    import turntable_log as tl

    args = sys.argv[1:] or ["sample_logs/TLM*turntable*.CSV"]
    paths = []
    for a in args:
        paths.extend(sorted(glob.glob(a)))
    cal = tl.fit(paths)
    orients = cal["orientations"]
    tilt = float(np.mean([o.platter_tilt_deg for o in orients]))
    rec = recommend(orients, cal["b_still"], tilt_floor_deg=tilt)

    print("=" * 74)
    print("GYRO CALIBRATION from %d orientations, %d leave-one-out fits"
          % (len(orients), rec["n_jack"]))
    print("=" * 74)
    print()
    print("per-axis scale, counts per deg/s (datasheet 65.5)")
    for k, ax in enumerate("XYZ"):
        v, s = rec["counts_per_dps"][k], rec["cse"][k]
        e = rec["pairs"].get(ax)
        extra = ""
        if e is not None:
            extra = ("   sign-pair %.4f (used), halves agree %+.3f%%"
                     % (e["counts_per_dps"], 100 * e["diff_frac"]))
        print("  %s  fit %.4f +- %.4f  (%+.3f%% from datasheet)%s"
              % (ax, v, s, 100 * (v / 65.5 - 1), extra))
    spread = (rec["counts_per_dps"].max() / rec["counts_per_dps"].min() - 1)
    print("  axis-to-axis spread %.3f%%, uncertainty %.3f%% -> %s"
          % (100 * spread, 100 * rec["cse"].max() / 65.5,
             "REAL, and a single scalar cannot represent it"
             if spread > 3 * rec["cse"].max() / 65.5 else "not resolved"))
    print()
    print("bias, counts (MEASURED from the still runs, not fitted)")
    print("  %s" % np.round(rec["b_g"], 3))
    print()
    print("cross-axis terms, against a %.3f deg platter tilt" % tilt)
    for nl in rec["notes"]:
        print("  " + nl)
    print()
    print("M_g_inv, counts -> rad/s, which is what the firmware stores:")
    for r in range(3):
        print("  " + "  ".join("%+.10f" % v for v in rec["M_g_inv"][r]))
    print()
    print("the full fit, for the record - these are the terms being set aside:")
    for r in range(3):
        print("  " + "  ".join("%+9.2f" % v for v in rec["M_g_full"][r]))
    print("  as a % of the diagonal: " + "  ".join(
        "%s%s %+.3f%%" % ("XYZ"[r], "XYZ"[c],
                          100 * rec["M_g_full"][r, c] / rec["M_g_full"][c, c])
        for c in range(3) for r in range(3) if r != c))
    print()
    print("SEND THESE:")
    for ln in cal_lines(rec):
        print("  " + ln)
