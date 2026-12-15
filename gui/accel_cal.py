# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Six-position accelerometer calibration from a hand-held log.

Gravity was placed along plus and minus each axis. Two independent estimators
are run, because they fail in different ways and the difference between them is
the most useful number in here:

  SIGN-AWARE  pairs the +i and -i orientations:
                  bias  = (reading_+i + reading_-i) / 2
                  scale = (reading_+i - reading_-i) / 2g
              Simple and exactly what "I put gravity along each axis" means.
              But it ASSUMES the axis was actually vertical, and a hand-held
              box is not: a tilt of theta reads g*cos(theta), so the scale comes
              out low by 1 - theta^2/2. Five degrees is 0.4%, ten is 1.5%.

  NORM FIT    requires only that |a| = g in every orientation, whatever the
              orientation happened to be. It does not care about alignment at
              all. Fitted as a quadric (the classic ellipsoid fit) over every
              stationary sample.

If the two agree, the alignment was good enough and either will do. If they
disagree, the norm fit is the one to trust and the difference is a direct
measure of how far off vertical the box was.

NOT ESTIMABLE FROM THIS DATA: the cross-axis terms. An off-axis reading in a
hand-held orientation is the box being tilted OR the sensor being
cross-coupled, and six unknown attitudes cannot separate those. The turntable
can, because there the rotation axis is measured from gravity itself. The
off-axis residuals are reported so their size is known, not fitted.
"""

import os
import sys

import numpy as np

sys.path.insert(0, "Z:/Programming/Arduino/tsl_daq_claude/gui")
from telemetry_gui import parse_line

G0 = 9.80665
DATASHEET_LSB_PER_G = 8192.0        # +-4 g range
PATH = sys.argv[1] if len(sys.argv) > 1 else "TLM002.CSV"

# ---- load -----------------------------------------------------------------
rows = []
with open(PATH, "r", errors="replace") as fh:
    for line in fh:
        if line.startswith("$"):
            r = parse_line(line.strip())
            if r:
                rows.append(r)
print("%s: %d parsed records" % (os.path.basename(PATH), len(rows)))
if len(rows) < 500:
    sys.exit("not enough data")

t = np.array([r.get("uptime", np.nan) for r in rows], float)
A = np.c_[[np.array([r.get(k, np.nan) for r in rows], float)
           for k in ("accelX", "accelY", "accelZ")]].T
G = np.c_[[np.array([r.get(k, np.nan) for r in rows], float)
           for k in ("gyroX", "gyroY", "gyroZ")]].T
ok = np.isfinite(A).all(axis=1) & np.isfinite(G).all(axis=1) & np.isfinite(t)
t, A, G = t[ok], A[ok], G[ok]
print("  %.1f s of data at %.1f Hz"
      % (t[-1] - t[0], len(t) / max(t[-1] - t[0], 1e-9)))


# ---- find the stationary stretches ----------------------------------------
def rolling_std(x, w):
    """Standard deviation in a centred window, same length as x."""
    c = np.cumsum(np.insert(x, 0, 0.0))
    c2 = np.cumsum(np.insert(x * x, 0, 0.0))
    n = len(x)
    lo = np.clip(np.arange(n) - w // 2, 0, n)
    hi = np.clip(np.arange(n) + w // 2 + 1, 0, n)
    cnt = np.maximum(hi - lo, 1)
    m = (c[hi] - c[lo]) / cnt
    v = (c2[hi] - c2[lo]) / cnt - m * m
    return np.sqrt(np.maximum(v, 0.0))


W = 41
# Gyro VARIANCE, not magnitude: the bias is unknown at this point and a
# variance does not care about it. A hand resting on the bench shows up here
# long before it shows up in the accelerometer.
gstd = np.maximum.reduce([rolling_std(G[:, i], W) for i in range(3)])
astd = np.maximum.reduce([rolling_std(A[:, i], W) for i in range(3)])


def find_still(gt, at):
    return (gstd < gt) & (astd < at)


# THE GATE HAS TO ADAPT, because some faces could not be laid flat and were
# held instead. A held box has far more gyro variance than a resting one - on
# synthetic data with a realistic hand, a fixed 20-count threshold threw both
# held faces away entirely and left two axes with gravity in only one
# direction, where bias and scale are not separable at all.
#
# So sweep the threshold and take the TIGHTEST one that still sees gravity both
# ways up on all three axes. Repositioning between faces is rejected by the
# ACCELEROMETER variance, which is enormous while the box is being moved and
# modest while it is merely held, so loosening the gyro gate does not let the
# transitions in.
print("\ngyro gate sweep - the tightest that covers all six faces wins:")
chosen = None
for gt in (20.0, 40.0, 80.0, 150.0, 300.0, 600.0):
    cand = find_still(gt, 120.0)
    if cand.sum() < 500:
        print("  %5.0f counts: only %d samples" % (gt, cand.sum()))
        continue
    d = A[cand] / np.linalg.norm(A[cand], axis=1)[:, None]
    cover = [int((d[:, i] > 0.7).sum()) > 100 and int((d[:, i] < -0.7).sum()) > 100
             for i in range(3)]
    print("  %5.0f counts: %6d samples, both-sign coverage on %s"
          % (gt, cand.sum(), "".join(c and ax or "-"
                                     for c, ax in zip(cover, "XYZ")) or "none"))
    if all(cover) and chosen is None:
        chosen = gt
if chosen is None:
    chosen = 600.0
    print("  no threshold covered all six faces; using %.0f and flagging it"
          % chosen)
else:
    print("  using %.0f counts" % chosen)
still = find_still(chosen, 120.0)
print("stationary samples: %d of %d (%.1f%%)"
      % (still.sum(), len(still), 100.0 * still.mean()))

# contiguous runs of at least a second
runs = []
i = 0
while i < len(still):
    if still[i]:
        j = i
        while j + 1 < len(still) and still[j + 1]:
            j += 1
        if t[j] - t[i] >= 1.0:
            runs.append((i, j))
        i = j + 1
    else:
        i += 1
print("%d stationary stretches of 1 s or more" % len(runs))

# ---- cluster the stretches into orientations ------------------------------
# Two stretches are the same orientation if their mean gravity vectors point
# within 15 degrees of each other. That merges a pause mid-orientation and
# still separates the six faces, which are 90 degrees apart.
clusters = []
for a, b in runs:
    m = A[a:b + 1].mean(axis=0)
    n = m / max(np.linalg.norm(m), 1e-9)
    for c in clusters:
        if float(n @ c["dir"]) > np.cos(np.radians(15.0)):
            c["idx"].append((a, b))
            allv = np.vstack([A[x:y + 1] for x, y in c["idx"]])
            c["mean"] = allv.mean(axis=0)
            c["dir"] = c["mean"] / np.linalg.norm(c["mean"])
            c["n"] = len(allv)
            break
    else:
        clusters.append(dict(idx=[(a, b)], mean=m, dir=n, n=b - a + 1))
clusters.sort(key=lambda c: -c["n"])
print("\n%d distinct orientations found" % len(clusters))

AXN = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
AXV = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0],
                [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
# Per-orientation stability, because some faces could not be laid flat - a
# connector was in the way - so those were held, and a held box is neither
# level nor perfectly still. Both show up here: `tilt` is how far off the
# nominal axis it sat, `spread` is how much the direction wandered while
# "stationary", and `|a| sd` is how much linear acceleration leaked in.
print("\n  #   samples   mean counts (x, y, z)      |a| g    nearest  tilt"
      "    spread   |a| sd")
used = []
for k, c in enumerate(clusters):
    m = c["mean"]
    mag = np.linalg.norm(m)
    dots = AXV @ c["dir"]
    j = int(np.argmax(dots))
    tilt = np.degrees(np.arccos(min(1.0, dots[j])))
    allv = np.vstack([A[x:y + 1] for x, y in c["idx"]])
    norms = np.linalg.norm(allv, axis=1)
    dirs = allv / norms[:, None]
    spread = np.degrees(np.arccos(np.clip(dirs @ c["dir"], -1, 1)))
    c["spread"] = float(np.percentile(spread, 95))
    c["magsd"] = float(norms.std() / DATASHEET_LSB_PER_G)
    used.append((j, k, tilt))
    print("  %2d  %7d   %7.1f %7.1f %7.1f   %6.4f    %s  %5.2f  %6.2f deg  %6.4f"
          % (k, c["n"], m[0], m[1], m[2], mag / DATASHEET_LSB_PER_G,
             AXN[j], tilt, c["spread"], c["magsd"]))

by_axis = {}
for j, k, tilt in used:
    if j not in by_axis or clusters[k]["n"] > clusters[by_axis[j]]["n"]:
        by_axis[j] = k
missing = [AXN[j] for j in range(6) if j not in by_axis]
print("\n  orientations matched to faces: %s"
      % ", ".join("%s=cluster %d" % (AXN[j], by_axis[j]) for j in sorted(by_axis)))
if missing:
    print("  MISSING: %s - those axes cannot be calibrated" % ", ".join(missing))
tilts = [tt for _j, _k, tt in used]
print("  alignment: median tilt from the nominal axis %.2f deg, worst %.2f deg"
      % (np.median(tilts), max(tilts)))
print("  a tilt of %.2f deg biases the sign-aware SCALE low by %.3f%%"
      % (max(tilts), 100.0 * (1.0 - np.cos(np.radians(max(tilts))))))
bad_tilt = [AXN[j] for j, k, tt in used if tt > 3.0]
if bad_tilt:
    print("  TILTED BEYOND 3 deg: %s - the sign-aware scale for those axes is"
          "\n    biased low; prefer the norm fit, which ignores orientation."
          % ", ".join(bad_tilt))
held = [AXN[j] for j, k, _t in used
        if clusters[k]["spread"] > 1.0 or clusters[k]["magsd"] > 0.004]
if held:
    print("  HELD, NOT RESTING: %s - the direction wandered or |a| was not"
          "\n    constant. Still usable by the norm fit, which only needs |a| = g,"
          "\n    and the trimming pass below drops whatever moved too much."
          % ", ".join(held))

# ---- estimator A: sign-aware pairs ---------------------------------------
print("\n=== A. sign-aware six-position ===")
bias_a = np.full(3, np.nan)
lsb_a = np.full(3, np.nan)
for ax in range(3):
    jp, jm = 2 * ax, 2 * ax + 1
    if jp not in by_axis or jm not in by_axis:
        print("  axis %s: missing a direction, skipped" % "XYZ"[ax])
        continue
    p = clusters[by_axis[jp]]["mean"][ax]
    m = clusters[by_axis[jm]]["mean"][ax]
    bias_a[ax] = (p + m) / 2.0
    lsb_a[ax] = (p - m) / 2.0
    print("  %s: +g reads %+8.1f, -g reads %+8.1f  ->  bias %+7.2f, "
          "%.1f counts/g (%.2f%% from datasheet)"
          % ("XYZ"[ax], p, m, bias_a[ax], lsb_a[ax],
             100.0 * (lsb_a[ax] / DATASHEET_LSB_PER_G - 1.0)))

# ---- estimator B: norm fit, alignment-free -------------------------------
print("\n=== B. norm fit (|a| = g, orientation irrelevant) ===")


def norm_fit(S):
    """Quadric fit: A x^2 + B y^2 + C z^2 + D x + E y + F z = 1."""
    x, y, z = S[:, 0], S[:, 1], S[:, 2]
    M = np.c_[x * x, y * y, z * z, x, y, z]
    sol, *_ = np.linalg.lstsq(M, np.ones(len(S)), rcond=None)
    Aq, Bq, Cq, Dq, Eq, Fq = sol
    b = np.array([-Dq / (2 * Aq), -Eq / (2 * Bq), -Fq / (2 * Cq)])
    const = 1.0 + Aq * b[0] ** 2 + Bq * b[1] ** 2 + Cq * b[2] ** 2
    return b, np.sqrt(const / np.array([Aq, Bq, Cq])), np.linalg.cond(M)


# Trim and refit. A face that had to be HELD because a connector was in the way
# carries samples with real linear acceleration in them, and those break the
# |a| = g premise rather than merely adding noise to it. Two rounds of dropping
# whatever sits furthest from the current sphere removes them without needing
# to know which face was which.
S = A[still]
bias_b, lsb_b, cond = norm_fit(S)
print("  pass 0: %d samples, condition number %.3g" % (len(S), cond))
for it in range(1, 3):
    r = np.abs(np.linalg.norm((S - bias_b) / lsb_b, axis=1) - 1.0)
    keep = r < max(0.01, np.percentile(r, 90))
    if keep.sum() < 200 or keep.all():
        break
    S = S[keep]
    bias_b, lsb_b, cond = norm_fit(S)
    print("  pass %d: %d samples kept (dropped %.1f%%), worst residual %.4f g"
          % (it, len(S), 100.0 * (1 - keep.mean()), r[keep].max()))
print("  bias      %+8.2f %+8.2f %+8.2f counts" % tuple(bias_b))
print("  counts/g  %8.1f %8.1f %8.1f" % tuple(lsb_b))
print("  vs datasheet 8192: %+.2f%% %+.2f%% %+.2f%%"
      % tuple(100.0 * (lsb_b / DATASHEET_LSB_PER_G - 1.0)))

# Directional coverage decides whether the CROSS terms are even estimable. Six
# clean faces give six directions, which is exactly enough for the six
# diagonal unknowns and nothing left over. A face that wandered while held
# sweeps extra directions, and if there are enough of them the full nine-term
# ellipsoid becomes conditioned.
dirs = (S - bias_b) / np.linalg.norm(S - bias_b, axis=1)[:, None]
cov = np.cov(dirs.T)
ev = np.sort(np.linalg.eigvalsh(cov))[::-1]
print("\n  directional coverage of the kept samples: eigenvalues %s"
      % np.round(ev, 4))
print("  (three similar values means the directions span the sphere; a small")
print("   third value means they lie near a plane and cross terms are not")
print("   recoverable from this data whatever the fit reports.)")

# PER-AXIS SIGN COVERAGE. The quadric fit will return a bias and a scale for an
# axis that was only ever sampled one way up, and both will be nonsense: with
# gravity only ever positive on an axis there is nothing to separate "the
# sensor reads high" from "the sensor is offset". If a face could not be laid
# down at all, this is what catches it.
print("\n  per-axis sign coverage among the kept samples:")
axis_ok = [True, True, True]
for i in range(3):
    d = dirs[:, i]
    npos = int((d > 0.7).sum())
    nneg = int((d < -0.7).sum())
    axis_ok[i] = npos > 100 and nneg > 100
    print("    %s: %6d samples near +, %6d near -   %s"
          % ("XYZ"[i], npos, nneg,
             "ok" if axis_ok[i] else "NOT SEPARABLE - bias and scale are "
                                     "confounded on this axis"))

print("\n=== the two against each other ===")
for ax in range(3):
    if np.isnan(lsb_a[ax]):
        continue
    print("  %s  bias %+7.2f vs %+7.2f (%+.2f)   counts/g %7.1f vs %7.1f (%+.2f%%)"
          % ("XYZ"[ax], bias_a[ax], bias_b[ax], bias_b[ax] - bias_a[ax],
             lsb_a[ax], lsb_b[ax], 100.0 * (lsb_b[ax] / lsb_a[ax] - 1.0)))

# ---- residuals ------------------------------------------------------------
print("\n=== residual |a| after correction, per orientation ===")
print("  #   nearest   raw |a| g    sign-aware    norm fit")
for k, c in enumerate(clusters):
    m = c["mean"]
    j = [jj for jj, kk, _t in used if kk == k][0]
    raw = np.linalg.norm(m) / DATASHEET_LSB_PER_G
    ra = np.linalg.norm((m - bias_a) / lsb_a) if not np.isnan(lsb_a).any() else np.nan
    rb = np.linalg.norm((m - bias_b) / lsb_b)
    print("  %2d    %s     %7.4f     %7.4f      %7.4f"
          % (k, AXN[j], raw, ra, rb))
allv = A[still]
for name, b, s in (("sign-aware", bias_a, lsb_a), ("norm fit", bias_b, lsb_b)):
    if np.isnan(s).any():
        continue
    mag = np.linalg.norm((allv - b) / s, axis=1)
    print("  %-11s over every stationary sample: mean %.5f g, sd %.5f, "
          "worst |err| %.4f g" % (name, mag.mean(), mag.std(),
                                  np.abs(mag - 1.0).max()))

# ---- what is NOT estimable ------------------------------------------------
print("\n=== off-axis readings: alignment, cross-axis, or both ===")
print("  In each orientation the two non-dominant axes should read their own")
print("  bias. What is left over is the box being tilted OR the sensor being")
print("  cross-coupled, and six unknown attitudes cannot separate them.")
print("  #   nearest   off-axis residual (g), after the norm-fit bias")
worst = 0.0
for k, c in enumerate(clusters):
    j = [jj for jj, kk, _t in used if kk == k][0]
    ax = j // 2
    corr = (c["mean"] - bias_b) / lsb_b
    off = [corr[i] for i in range(3) if i != ax]
    worst = max(worst, max(abs(v) for v in off))
    print("  %2d    %s      %+7.4f  %+7.4f" % (k, AXN[j], off[0], off[1]))
print("  worst off-axis %.4f g = %.2f deg of equivalent tilt"
      % (worst, np.degrees(np.arcsin(min(1.0, worst)))))

# ---- the lines to upload --------------------------------------------------
print("\n=== CAL lines for the car (counts -> SI, as the wire expects) ===")


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


for name, b, s in (("A sign-aware", bias_a, lsb_a), ("B norm fit", bias_b, lsb_b)):
    if np.isnan(s).any():
        continue
    Ta = np.diag(G0 / s)
    body = "TA " + " ".join("%.9g" % v for v in Ta.ravel())
    print("  # %s" % name)
    print("  CAL %s*%04X" % (body, crc16(body.encode())))
    body = "BA " + " ".join("%.9g" % v for v in b)
    print("  CAL %s*%04X" % (body, crc16(body.encode())))

print("\n=== verdict ===")
if not all(axis_ok):
    print("  Do NOT upload: %s lacks both-sign coverage, so its bias and scale"
          % ", ".join("XYZ"[i] for i in range(3) if not axis_ok[i]))
    print("  are confounded. Re-record that face, any way up that holds still.")
elif bad_tilt or held:
    print("  Use the NORM FIT. Some faces were tilted or held, which biases the")
    print("  sign-aware scale low but leaves the norm fit untouched - it only")
    print("  needs |a| = g, never knowing which way up the box was.")
else:
    print("  Either will do; they agree because the faces were flat and still.")
print("  Cross terms are NOT in this result and cannot be: an off-axis reading")
print("  from a hand-held face is tilt or cross-coupling and six unknown")
print("  attitudes cannot tell them apart. The turntable can, because there")
print("  the rotation axis is measured from gravity itself.")
