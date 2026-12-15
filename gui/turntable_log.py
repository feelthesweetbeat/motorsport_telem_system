# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Cut a turntable log into the still and spinning segments `turntable.py` wants.

One continuous recording per orientation (or several orientations in one file,
which happens as soon as the box gets handled mid-log), and this finds:

  * STILL runs - |gyro| at the noise floor AND the accelerometer steady, which
    is what separates "parked" from "being picked up and turned over";
  * SPIN HOLDS - |gyro| near this file's own hold level and not changing;
  * the RAMP either side of each hold, which is what `axis_from_rate_sweep`
    needs and is the best axis estimator available from a single platter speed.

WHY THE STILL RUN HAS TO BE MATCHED BY ORIENTATION, NOT BY TIME

A still run pins the gyro bias wherever it was recorded - omega is zero, so the
orientation is irrelevant to that. But `axis_from_static` takes the rotation
axis from the still reading, and for THAT the box must have been in the same
attitude. Picking the nearest still run in
time is wrong: in TLM003 the box was flipped mid-log, so the run before the
hold is 90 degrees away from the run after it.

Matching by attitude is itself not trivial, because the raw spinning mean is
tilted off the true axis by the centripetal term - 2 to 7 degrees across these
six logs. So the match is made against the RATE-SWEEP axis, which has no such
bias, and the tolerance is a few degrees rather than a fraction of one.

Run it as a script for a report:

    python turntable_log.py sample_logs/TLM00*turntable*.CSV
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import turntable as tt
from telemetry_gui import parse_line

# Counts of |gyro|. The measured noise floor on these logs is ~115 counts, so
# this is a wide margin and still a tiny fraction of a 13100-count spin.
STILL_MAX_COUNTS = 400.0
# Counts of per-axis accelerometer standard deviation in a 1 s window. A parked
# box reads a few counts; a hand-held one being turned reads hundreds. This is
# what rejects the handling periods that |gyro| alone lets through.
STILL_ACC_SD = 60.0
HOLD_FRACTION = 0.97        # of this file's own 95th-percentile |gyro|
HOLD_SD_COUNTS = 80.0       # |gyro| must be steady, not ramping
MIN_STILL_S = 8.0
MIN_HOLD_S = 10.0
MERGE_GAP_S = 2.0           # bridge a dropout inside one physical segment
MATCH_TOL_DEG = 8.0


def load(path):
    """Parse a '$'-prefixed telemetry CSV into (t, accel, gyro) raw counts."""
    rows = []
    with open(path, "r", errors="replace") as fh:
        for line in fh:
            if line.startswith("$"):
                r = parse_line(line.strip())
                if r:
                    rows.append(r)
    if not rows:
        raise ValueError("%s: no parsable records" % path)
    t = np.array([r.get("uptime", np.nan) for r in rows], float)
    A = np.array([[r.get(k, np.nan) for k in ("accelX", "accelY", "accelZ")]
                  for r in rows], float)
    G = np.array([[r.get(k, np.nan) for k in ("gyroX", "gyroY", "gyroZ")]
                  for r in rows], float)
    ok = np.isfinite(t) & np.isfinite(A).all(1) & np.isfinite(G).all(1)
    return t[ok], A[ok], G[ok]


def _rolling_max_sd(X, w):
    """Worst per-axis standard deviation in a centred window of w samples."""
    n = len(X)
    c = np.cumsum(np.vstack([np.zeros(X.shape[1]), X]), axis=0)
    c2 = np.cumsum(np.vstack([np.zeros(X.shape[1]), X * X]), axis=0)
    lo = np.clip(np.arange(n) - w // 2, 0, n)
    hi = np.clip(np.arange(n) + w // 2 + 1, 0, n)
    cnt = np.maximum(hi - lo, 1)[:, None]
    m = (c[hi] - c[lo]) / cnt
    v = (c2[hi] - c2[lo]) / cnt - m * m
    return np.sqrt(np.maximum(v, 0.0)).max(axis=1)


def _runs(mask, t, min_s, merge_gap_s=MERGE_GAP_S):
    """Contiguous True runs of at least min_s seconds, as (i0, i1) half-open."""
    idx = np.flatnonzero(mask)
    if len(idx) == 0:
        return []
    breaks = np.flatnonzero(np.diff(t[idx]) > merge_gap_s)
    groups = np.split(idx, breaks + 1)
    out = []
    for g in groups:
        if t[g[-1]] - t[g[0]] >= min_s:
            out.append((int(g[0]), int(g[-1]) + 1))
    return out


def segment(t, A, G, hz=None):
    """Find the still runs and the spin holds in one log.

    Returns (still_runs, hold_runs, sweep_runs), each a list of (i0, i1). A
    sweep run is a hold extended over the ramps either side of it, which is
    what `axis_from_rate_sweep` wants.
    """
    if hz is None:
        hz = len(t) / max(t[-1] - t[0], 1e-9)
    w = max(5, int(round(hz)))
    gm = np.linalg.norm(G, axis=1)
    acc_sd = _rolling_max_sd(A, w)
    gm_sd = _rolling_max_sd(gm[:, None], w)

    still = (gm < STILL_MAX_COUNTS) & (acc_sd < STILL_ACC_SD)
    level = np.percentile(gm, 95)
    hold = (gm > HOLD_FRACTION * level) & (gm_sd < HOLD_SD_COUNTS)

    still_runs = _runs(still, t, MIN_STILL_S)
    hold_runs = _runs(hold, t, MIN_HOLD_S)

    # A sweep is the hold grown outwards while the rate is still falling away
    # toward the noise floor: that captures the ramp without crossing into the
    # next orientation, because a ramp is monotone and handling is not.
    sweeps = []
    for i0, i1 in hold_runs:
        a = i0
        while a > 0 and gm[a - 1] < gm[a] + 60.0 and gm[a - 1] > STILL_MAX_COUNTS:
            a -= 1
        b = i1
        n = len(gm)
        while b < n and gm[b] < gm[b - 1] + 60.0 and gm[b] > STILL_MAX_COUNTS:
            b += 1
        sweeps.append((a, b))
    return still_runs, hold_runs, sweeps


STD_RPM = (tt.RPM_33, tt.RPM_45, tt.RPM_78)


def detect_rpm(rate_counts, lsb_per_dps=65.5, tol=0.10):
    """Snap a measured hold rate to the nearest standard platter speed.

    Guessing is safe here because the three speeds are 35% and 73% apart while
    the gyro scale is in doubt by well under 1%, so there is no overlap. Passing
    the wrong rpm is otherwise a silent 35% scale error - `turntable_result.py`
    defaulted to 33 1/3 on a 45 RPM log and produced exactly that, which is why
    this exists.
    """
    dps = rate_counts / lsb_per_dps
    best = min(STD_RPM, key=lambda r: abs(dps - rpm_to_dps_(r)))
    if abs(dps - rpm_to_dps_(best)) / rpm_to_dps_(best) > tol:
        return None
    return best


def rpm_to_dps_(rpm):
    return rpm * 6.0


def orientations(paths, rpm="auto", radius_m=None, accel_cal=None,
                 verbose=True):
    """Build one `turntable.Orientation` per spin hold found across the logs.

    EVERY hold in every file becomes an orientation. The original version kept
    only the longest hold per file, which was right when each file held one
    orientation and silently discarded five of six once the protocol changed to
    "one file, all orientations".

    The axis comes from `axis_from_rate_sweep` when the window spans enough of
    the rate range AND at least two revolutions of ramp - it needs no static
    reference and carries no centripetal bias - and falls back to
    `axis_from_static` otherwise. Never the spinning mean, which the centripetal
    term tilts by atan(Omega^2 r / g). Each hold is paired with the still run CLOSEST IN ATTITUDE, not
    in time, because the box gets flipped mid-log.

    Every still run in every file is also returned separately as a bias row:
    omega is zero in all of them, so the attitude does not matter for that.

    Returns (orientations, bias_rows, notes).
    """
    if accel_cal is None:
        accel_cal = tt.accel_cal_known()
    out = []
    bias_rows = []
    notes = []
    for path in paths:
        base = os.path.basename(path).replace(".CSV", "").replace(".csv", "")
        t, A, G = load(path)
        hz = len(t) / max(t[-1] - t[0], 1e-9)
        still_runs, hold_runs, sweeps = segment(t, A, G, hz)
        for j0, j1 in still_runs:
            bias_rows.append(dict(file=base, t0=t[j0] - t[0],
                                  t1=t[j1 - 1] - t[0],
                                  secs=t[j1 - 1] - t[j0],
                                  gyro=G[j0:j1].mean(axis=0),
                                  accel=A[j0:j1].mean(axis=0),
                                  n=j1 - j0))
        if not hold_runs:
            notes.append("%s: no spin hold found" % base)
            continue
        if not still_runs:
            notes.append("%s: holds but no still run; skipped" % base)
            continue

        b_file = np.array([G[j0:j1].mean(axis=0)
                           for j0, j1 in still_runs]).mean(axis=0)
        multi = len(hold_runs) > 1
        for n, ((i0, i1), (a, b)) in enumerate(zip(hold_runs, sweeps)):
            name = "%s#%d" % (base, n + 1) if multi else base
            secs = t[i1 - 1] - t[i0]
            rate = float(np.linalg.norm(G[i0:i1].mean(axis=0) - b_file))
            if rpm == "auto":
                this_rpm = detect_rpm(rate)
                if this_rpm is None:
                    notes.append("%s: hold rate %.0f counts (%.1f deg/s) is "
                                 "not near any standard platter speed; skipped"
                                 % (name, rate, rate / 65.5))
                    continue
            else:
                this_rpm = rpm
                exp = rpm_to_dps_(rpm) * 65.5
                if abs(rate - exp) / exp > 0.10:
                    notes.append("%s: hold rate %.0f counts but %.3f RPM was "
                                 "requested, which expects %.0f - check the rpm"
                                 % (name, rate, rpm, exp))

            # --- the axis, best estimator the window supports ---
            u = None
            how = ""
            try:
                u, _slope, span = tt.axis_from_rate_sweep(
                    A[a:b], G[a:b], accel_cal)
                how = "rate sweep, %.1f s, %.0f%% of the rate range" % (
                    t[b - 1] - t[a], 100 * span)
            except ValueError as exc:
                notes.append("%s: rate sweep unusable (%s)" % (name, exc))

            # --- the still run closest in ATTITUDE ---
            best = None
            for j0, j1 in still_runs:
                us = accel_cal["T_a"] @ (A[j0:j1].mean(axis=0)
                                         - accel_cal["b_a"])
                us = us / np.linalg.norm(us)
                if u is None:
                    d = 0.0
                else:
                    d = np.degrees(np.arccos(min(1.0, abs(us @ u))))
                if best is None or d < best[0]:
                    best = (d, j0, j1)
            d, j0, j1 = best
            if u is not None and d > MATCH_TOL_DEG:
                notes.append("%s: nearest still run is %.1f deg from the spin "
                             "axis - the box moved; skipped" % (name, d))
                continue
            if u is None:
                u = tt.axis_from_static(A[j0:j1].mean(axis=0), accel_cal)
                how = "static reading (no usable ramp)"

            o = tt.Orientation(name, A[j0:j1].mean(axis=0),
                               G[j0:j1].mean(axis=0),
                               A[i0:i1].mean(axis=0), G[i0:i1].mean(axis=0),
                               rpm=this_rpm, radius_m=radius_m,
                               axis_override=u)
            o.hold_s = secs
            o.hold_t = (t[i0] - t[0], t[i1 - 1] - t[0])
            o.still_t = (t[j0] - t[0], t[j1 - 1] - t[0])
            o.still_s = t[j1 - 1] - t[j0]
            o.axis_how = how
            o.still_match_deg = d
            o.n_hold = i1 - i0
            o.n_still = j1 - j0
            o.source_file = base
            o.platter_tilt_deg, _amp, o.platter_verdict = \
                tt.check_platter_level(t[i0:i1], A[i0:i1], this_rpm,
                                       lsb_per_g=8243.9)
            o.rate_slope, o.rate_drift_frac, o.rate_verdict = \
                tt.check_rate_stability(t[i0:i1], G[i0:i1], axis_hint=None)
            o.hold_rate_counts = float(np.linalg.norm(G[i0:i1].mean(axis=0)))
            out.append(o)
            if verbose:
                print("%-34s %5.2f RPM  hold %5.1f s  still %5.1f s (%4.1fd)  %s"
                      % (name[:34], this_rpm, secs, o.still_s, d, how))
    return out, bias_rows, notes


def fit(paths, rpm="auto", accel_cal=None, radius_m=None,
        free_speed=None):
    """Segment, fit, and return everything, including the extra bias rows.

    Every still run across every file becomes a bias row, not just the one
    matched to each hold: omega is identically zero in all of them, so they all
    measure b_g directly and there is no reason to throw the rest away.

    THE BIAS IS NOT FITTED, IT IS MEASURED. b_g comes from the mean of every
    still run and is then HELD, because a still run measures it directly with
    about 1 count of scatter while the spin rows see it only through the model -
    so the platter tilt pushes them all one way and letting them vote moved the
    Z bias 12.7 counts off the measured value. `fit_bias=True` reverts to
    fitting it, for comparison.

    `free_speed` gives each orientation its own platter speed. It defaults to
    OFF, and on these logs that is right: the apparent 1.7% spread between files
    turned out to be an artefact of comparing |mean(G)| WITH the bias still in
    it, which adds for a +axis run and subtracts for a -axis one. Corrected, the
    six recordings agree to 0.07%. Turn it on only if `sign_pairs()` shows a
    real disagreement.
    """
    if accel_cal is None:
        accel_cal = tt.accel_cal_known()
    orients, bias_rows, notes = orientations(paths, rpm=rpm,
                                             accel_cal=accel_cal,
                                             radius_m=radius_m)
    if len(orients) < 4:
        raise ValueError("only %d usable orientations" % len(orients))
    extra = [b["gyro"] for b in bias_rows]
    b_still = np.array(extra, float).mean(axis=0)
    b_still_sd = np.array(extra, float).std(axis=0)
    if free_speed is None:
        free_speed = False
    cal = tt.calibrate_all(orients, accel_cal=accel_cal)
    if free_speed:
        cal["gyro"] = tt.fit_gyro_free_speed(orients, accel_cal=accel_cal,
                                             extra_static_gyro=extra)
    else:
        cal["gyro"] = tt.fit_gyro(orients, accel_cal=accel_cal,
                                  fix_bias=b_still)
    cal["gyro_fitted_bias"] = tt.fit_gyro(orients, accel_cal=accel_cal,
                                          extra_static_gyro=extra)
    cal["free_speed"] = free_speed
    cal["b_still"] = b_still
    cal["b_still_sd"] = b_still_sd
    cal["orientations"] = orients
    cal["bias_rows"] = bias_rows
    cal["notes"] = notes
    return cal


def sign_pairs(orients, b_g, accel_cal=None):
    """Hold rates grouped into +axis / -axis pairs: the platter-speed check.

    `|M_g u|` is identically `|M_g (-u)|`, so once the BIAS IS REMOVED a
    difference between the two recordings of one axis is the platter speed, not
    the gyro. This is the only check on platter speed that needs no stopwatch,
    and it is the reason for recording each axis both ways up.

    `b_g` is not optional and the first version of this got it wrong by leaving
    it out. |mean(G)| carries the bias, which adds for a +axis run and subtracts
    for a -axis one, so comparing raw magnitudes manufactures a difference of
    exactly `2|b_axis|` - on these logs 0.62%, 0.56% and 1.58% on X, Y and Z,
    which read convincingly like a belt-drive speed problem and was not one.
    """
    if accel_cal is None:
        accel_cal = tt.accel_cal_known()
    b_g = np.asarray(b_g, float)
    tagged = []
    for o in orients:
        u = o.axis(accel_cal)
        k = int(np.argmax(np.abs(u)))
        rate = float(np.linalg.norm(np.asarray(o.gyro_spin, float) - b_g))
        tagged.append(("%s%s" % ("+" if u[k] > 0 else "-", "XYZ"[k]), o, rate))
    out = []
    for ax in "XYZ":
        p = [(o, r) for t, o, r in tagged if t == "+" + ax]
        m = [(o, r) for t, o, r in tagged if t == "-" + ax]
        if p and m:
            a, b = p[0][1], m[0][1]
            out.append(dict(axis=ax, plus=p[0][0].name, minus=m[0][0].name,
                            plus_counts=a, minus_counts=b,
                            diff_counts=b - a, diff_frac=(b - a) / a))
    return out


if __name__ == "__main__":
    import glob

    args = sys.argv[1:] or ["sample_logs/TLM*turntable*.CSV"]
    paths = []
    for a in args:
        paths.extend(sorted(glob.glob(a)))
    if not paths:
        sys.exit("no logs matched")
    print("%d logs" % len(paths))
    cal = fit(paths)
    g = cal["gyro"]
    print()
    print(tt.report(cal))

    print()
    print("per-orientation diagnostics")
    print("  %-30s %9s %8s %7s %s"
          % ("file", "|w| cts", "drift %", "tilt", "axis source"))
    for o in cal["orientations"]:
        print("  %-30s %9.1f %8.3f %6.2fd %s"
              % (o.name[:30], o.hold_rate_counts, 100 * o.rate_drift_frac,
                 o.platter_tilt_deg, o.axis_how))

    sp = sign_pairs(cal["orientations"], cal["b_still"])
    if sp:
        print()
        print("SIGN-PAIR CHECK, bias removed - |M_g u| = |M_g (-u)| identically,")
        print("so a difference here is the platter speed, not the gyro:")
        for e in sp:
            print("  %s axis: %9.1f vs %9.1f counts -> %+.3f%%   (%.2f counts/deg/s)"
                  % (e["axis"], e["plus_counts"], e["minus_counts"],
                     100 * e["diff_frac"],
                     0.5 * (e["plus_counts"] + e["minus_counts"]) / 200.0))

    if cal.get("free_speed"):
        print()
        print("platter speed fitted PER ORIENTATION (geometric mean pinned to")
        print("the nominal %.3f RPM):" % cal["orientations"][0].rpm)
        for o, s, r in zip(cal["orientations"], g["speeds"], g["rpm_fitted"]):
            print("  %-30s %+.3f%%  -> %.3f RPM"
                  % (o.name[:30], 100 * (s - 1.0), r))
        print("  spread %.2f%%" % (100 * g["speed_spread"]))

    print()
    print("bias: MEASURED from %d still runs, not fitted"
          % len(cal["bias_rows"]))
    print("  mean %s counts, sd %s between runs"
          % (np.round(cal["b_still"], 3), np.round(cal["b_still_sd"], 3)))
    f = cal["gyro_fitted_bias"]
    print("  letting the spin rows vote instead gives %s"
          % np.round(f["b_g"], 3))
    print("  i.e. %s counts off the direct measurement - that is the platter"
          % np.round(f["b_g"] - cal["b_still"], 2))
    print("  tilt leaking through the axis, so the measured value is kept.")
    print("  (its M_g would be counts/deg/s %s)"
          % np.round(f["counts_per_dps"], 4))

    if cal["notes"]:
        print()
        print("notes:")
        for n in cal["notes"]:
            print("  " + n)
