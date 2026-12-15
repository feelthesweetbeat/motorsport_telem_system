# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Editing a centreline by hand: control points, a spline, and 1 m again.

WHY THIS IS NOT "DRAG THE 1 m POINTS".

A centreline is four to five thousand points at 1 m. Nobody corrects a corner
by dragging four thousand handles, and if they could, the result would not be
a centreline: moving points one at a time puts kinks between them, and the
projection reads a kink as a curvature spike and jitters `s` across it.

So the editable object is a SPARSE CONTROL POLYGON with a smooth curve through
it, and the 1 m points are regenerated from that curve afterwards. Three
consequences worth being explicit about, because they are the whole design:

 1. The control points are DERIVED from the existing centreline, not invented,
    and the derivation is CHECKED. Ramer-Douglas-Peucker gives a first set,
    then `derive()` renormalises, measures where the spline still differs from
    the original, and inserts another control point in each stretch that is
    out - until the whole lap is reproduced inside a stated tolerance. That
    loop is the difference between a usable editor and a destructive one:
    RDP alone, at a 0.5 m chord tolerance, left Chuckwalla 10.2 m out in the
    corners, because a tolerance on the chord says nothing about the spline
    through it. Refined to 0.25 m, every venue here lands at 0.17-0.24 m worst
    case and ~0.05 m rms, for 27-211 control points. Entering edit mode is
    allowed to cost a quarter of the point spacing and no more, and the editor
    prints the figure rather than asking anyone to take it on trust.

 2. The curve through them is C1 and interpolating. Each control point carries
    its own tangent, and where that tangent comes from matters as much as the
    positions: seeded from the ORIGINAL 1 m curve (`curve_tangents()`), not
    from the neighbouring control points, which alone halved the error before
    any refinement. A cubic Hermite segment between two points with those
    tangents passes exactly through both and leaves no kink at either, so the
    curve stays smooth across an edit the way a Gaussian-smoothed OSM trace
    does - without re-smoothing, which would cut every corner a second time.
    (That is the same reason fetch_track.reverse_track() refuses to re-smooth.)
    A tangent may be left automatic, meaning "follow the neighbours": that is
    what a point gets when it is dragged or newly inserted, and it is what
    keeps an edit local - the untouched points either side keep the tangents
    the original curve had, so the correction stops where the user stopped.

 3. Renormalising is arc-length resampling, through the SAME
    fetch_track.resample_closed() that built every track in this project. A
    hand-corrected centreline is then byte-for-byte the same kind of object as
    a fetched one: uniform 1 m spacing, `s` recomputed from the geometry, no
    special case anywhere downstream.

WHAT MOVING A CENTRELINE COSTS. `s` is measured along it, so every reference
lap and every sector boundary for the venue is indexed against the old curve.
Moving the curve under them does not move them. See `geometry_shift()` and the
warning the editor prints: anchor_moved_m() in analysis.py will NOT catch this,
because s = 0 can stay exactly where it was while the curve beneath it moves.
"""

import datetime
import math

import numpy as np

import fetch_track as ft

# How long a tangent handle is drawn, in metres of the track's own frame. The
# stored tangent is a derivative with respect to arc length, so it is a unit
# vector where the curve is straight; this only scales it for the screen.
TANGENT_HANDLE_M = 30.0

# No two control points may sit closer than this along the lap. A close pair
# is not a finer edit: the span between them is short, so the three-point
# tangent estimate across it means nothing, and dragging either one spikes the
# curve. Measured on the testbed, a pair 1.9 m apart gave a drag gain of 2.6 -
# the curve moved 12 m for a 4.7 m drag - where well-spaced handles give 1.00.
MIN_HANDLE_GAP_M = 4.0

# Dense sampling step along the spline before resampling, in metres. A quarter
# of the target spacing: fine enough that arc length through the resample is
# accurate to millimetres, coarse enough that a 5 km lap is 20k points.
DENSE_STEP_M = 0.25


# ---------------------------------------------------------------- simplifying
def _chord_dist(px, py, ax, ay, bx, by):
    """Perpendicular distance of each point from the infinite line a-b."""
    dx, dy = bx - ax, by - ay
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return np.hypot(px - ax, py - ay)
    return np.abs(dx * (ay - py) - dy * (ax - px)) / n


def _rdp_arc(x, y, i0, i1, tol, keep):
    """Ramer-Douglas-Peucker between two anchors of an OPEN polyline.

    Iterative, not recursive: a 5000-point arc with a tight tolerance recurses
    deeper than Python allows.
    """
    stack = [(i0, i1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        d = _chord_dist(x[a + 1:b], y[a + 1:b], x[a], y[a], x[b], y[b])
        if d.size == 0:
            continue
        k = int(np.argmax(d))
        if d[k] <= tol:
            continue
        m = a + 1 + k
        keep.add(m)
        stack.append((a, m))
        stack.append((m, b))


def control_points(x, y, tol=0.5):
    """Indices into a closed centreline of the points worth editing by hand.

    `tol` is the most the simplified polygon may stray from the original, in
    metres. 0.5 m is a sensible default: half the point spacing, so the control
    polygon is already within the quantisation of the thing it describes, and
    the spline through it is closer still.

    Index 0 is ALWAYS kept. It is s = 0, the anchor every reference lap and
    every sector boundary is measured from, and it must survive an edit it was
    not part of.
    """
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    n = len(x)
    if n < 8:
        return np.arange(n)
    # A closed curve has no ends to anchor RDP to, so make two: index 0, and
    # whatever lies farthest from it - roughly the opposite side of the lap.
    far = int(np.argmax((x - x[0]) ** 2 + (y - y[0]) ** 2))
    ox = np.append(x, x[0])              # open it up, duplicate endpoint
    oy = np.append(y, y[0])
    keep = {0, far, n}
    _rdp_arc(ox, oy, 0, far, tol, keep)
    _rdp_arc(ox, oy, far, n, tol, keep)
    idx = sorted(i % n for i in keep)
    return np.array(sorted(set(idx)), dtype=int)


# -------------------------------------------------------------------- tangents
def tangents(px, py):
    """One tangent per control point, from its neighbours, for a closed loop.

    The non-uniform three-point estimate: a weighted mean of the two adjacent
    secants, each weighted by the length of the OPPOSITE interval,

        m_i = (d_i * s_{i-1} + d_{i-1} * s_i) / (d_{i-1} + d_i)

    With equal spacing this collapses to (P_{i+1} - P_{i-1}) / 2d, which is
    plain Catmull-Rom. With unequal spacing - which is the normal case here,
    since RDP leaves 60 m straights next to 3 m corner steps - it leans on the
    nearer neighbour instead of letting a long span dominate and overshoot.

    The result is a derivative with respect to ARC LENGTH, so it is a unit
    vector wherever the curve is straight. That makes it meaningful to show as
    a handle and to compare against a user override.
    """
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    n = len(px)
    if n < 3:
        return np.zeros(n), np.zeros(n)
    nxt = np.roll(np.arange(n), -1)
    prv = np.roll(np.arange(n), 1)
    dx_n, dy_n = px[nxt] - px, py[nxt] - py
    dx_p, dy_p = px - px[prv], py - py[prv]
    d_n = np.hypot(dx_n, dy_n)
    d_p = np.hypot(dx_p, dy_p)
    d_n = np.where(d_n > 1e-9, d_n, 1e-9)
    d_p = np.where(d_p > 1e-9, d_p, 1e-9)
    sx_n, sy_n = dx_n / d_n, dy_n / d_n
    sx_p, sy_p = dx_p / d_p, dy_p / d_p
    w = d_p + d_n
    return ((d_n * sx_p + d_p * sx_n) / w,
            (d_n * sy_p + d_p * sy_n) / w)


def effective_tangents(px, py, tx=None, ty=None):
    """The tangents actually used: the estimate, with overrides substituted.

    An override is any finite entry in `tx`/`ty`; NaN means "work it out from
    the neighbours". Storing it that way means a point the user never touched
    keeps following its neighbours when THEY are dragged, which is what makes
    editing one corner feel local.
    """
    ax, ay = tangents(px, py)
    if tx is None or ty is None:
        return ax, ay
    tx = np.asarray(tx, float)
    ty = np.asarray(ty, float)
    use = np.isfinite(tx) & np.isfinite(ty)
    return np.where(use, tx, ax), np.where(use, ty, ay)


# ---------------------------------------------------------------------- spline
def spline_segments(px, py, tx=None, ty=None, step=DENSE_STEP_M):
    """Dense samples of the closed spline, plus which span each one came from.

    Returns the loop WITHOUT a duplicated endpoint, the same convention every
    centreline in this project uses. The span index is what lets a click on
    the curve be turned back into a place in the control polygon.
    """
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    n = len(px)
    if n < 3:
        return px.copy(), py.copy(), np.arange(n)
    mx, my = effective_tangents(px, py, tx, ty)
    nxt = np.roll(np.arange(n), -1)
    d = np.hypot(px[nxt] - px, py[nxt] - py)
    out_x, out_y, out_i = [], [], []
    for i in range(n):
        j = (i + 1) % n
        di = d[i]
        if di < 1e-9:
            continue
        k = max(2, int(math.ceil(di / max(1e-6, step))))
        u = np.linspace(0.0, 1.0, k, endpoint=False)
        u2, u3 = u * u, u * u * u
        h00 = 2 * u3 - 3 * u2 + 1
        h10 = u3 - 2 * u2 + u
        h01 = -2 * u3 + 3 * u2
        h11 = u3 - u2
        # Tangents are per unit arc length, so a Hermite span of chord length
        # di needs them scaled by di to be the derivative w.r.t. u.
        out_x.append(h00 * px[i] + h10 * (mx[i] * di)
                     + h01 * px[j] + h11 * (mx[j] * di))
        out_y.append(h00 * py[i] + h10 * (my[i] * di)
                     + h01 * py[j] + h11 * (my[j] * di))
        out_i.append(np.full(k, i, dtype=int))
    if not out_x:
        return px.copy(), py.copy(), np.arange(n)
    return (np.concatenate(out_x), np.concatenate(out_y),
            np.concatenate(out_i))


def spline(px, py, tx=None, ty=None, step=DENSE_STEP_M):
    """Dense samples of the closed cubic Hermite spline through the controls."""
    sx, sy, _i = spline_segments(px, py, tx, ty, step)
    return sx, sy


# ------------------------------------------------------------------- the edits
def insert(px, py, tx, ty, qx, qy, step=DENSE_STEP_M, min_gap_m=3.0):
    """Add a control point where the curve passes closest to (qx, qy).

    The new point goes ON the curve, not at the click, and it is given the
    curve's own tangent there - so adding a handle moves nothing. It is a place
    to grab, and the geometry changes only when it is dragged. Anything else
    would mean a click near the line quietly altered the venue.

    Refused when the curve's nearest point is within `min_gap_m` of a handle
    that already exists. Two control points a few centimetres apart are not a
    finer edit, they are a kink waiting to happen: the span between them is
    short, the tangent estimate across it is meaningless, and dragging either
    one puts a spike in the centreline rather than a correction. The editor
    says "there is already a handle there" and the user drags that one.

    Returns (px, py, tx, ty, i) with i the index of the new point, or None.
    """
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    sx, sy, si = spline_segments(px, py, tx, ty, step)
    k = int(np.argmin((sx - qx) ** 2 + (sy - qy) ** 2))
    if np.hypot(px - sx[k], py - sy[k]).min() < min_gap_m:
        return None
    seg = int(si[k])
    # The curve's tangent at the insertion point, from its neighbouring dense
    # samples - a central difference on a 0.25 m step.
    a, b = (k - 1) % len(sx), (k + 1) % len(sx)
    dx, dy = sx[b] - sx[a], sy[b] - sy[a]
    d = math.hypot(dx, dy) or 1.0
    at = seg + 1
    return (np.insert(px, at, sx[k]), np.insert(py, at, sy[k]),
            np.insert(np.asarray(tx, float), at, dx / d),
            np.insert(np.asarray(ty, float), at, dy / d), at)


def nearest_span(px, py, qx, qy):
    """Where in a closed loop of points (qx, qy) belongs: the index to insert at.

    The span whose SEGMENT the click is nearest to, so a new point lands
    between the two it sits between rather than at the end of the list.

    That distinction is the difference between tracing a loop and crossing it.
    Appending works only while points are being laid down in order; the moment
    one is removed from the middle and clicked in again, appending puts it
    after the last point and the loop crosses itself. Measured on a 16-point
    oval: 1453 m became 1901 m, and the closest self-approach - the hard limit
    on the projection window - fell from 150 m to 0.7 m.

    It also appends correctly while tracing: a click past the end of a partial
    chain is nearest the long closing chord, and inserting into that span puts
    it at the end, which is what was wanted.
    """
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    n = len(px)
    if n < 2:
        return n
    ax, ay = px, py
    ex, ey = np.roll(px, -1) - ax, np.roll(py, -1) - ay
    elen = np.maximum(ex * ex + ey * ey, 1e-12)
    t = np.clip(((qx - ax) * ex + (qy - ay) * ey) / elen, 0.0, 1.0)
    d = np.hypot(qx - (ax + t * ex), qy - (ay + t * ey))
    return int(np.argmin(d)) + 1


def delete(px, py, tx, ty, i, minimum=6):
    """Drop control point `i`, unless that would leave too few to be a loop.

    Index 0 is refused outright: it is s = 0. Deleting it would move the anchor
    every reference lap for this venue is indexed from, as a side effect of
    tidying up a handle.
    """
    n = len(px)
    if n <= minimum or not (0 <= i < n):
        return None
    if i == 0:
        return None
    keep = np.ones(n, dtype=bool)
    keep[i] = False
    return (np.asarray(px, float)[keep], np.asarray(py, float)[keep],
            np.asarray(tx, float)[keep], np.asarray(ty, float)[keep])


def curve_tangents(x, y, idx, spacing=1.0, half_m=2.0):
    """Unit tangent of the ORIGINAL curve at each control point.

    Not the tangent of the control polygon. The difference is not cosmetic: on
    these eight venues, seeding the spline with the real curve's tangents
    rather than the neighbouring control points' halved the worst-case error
    before any refinement at all (Chuckwalla 10.2 m -> 4.0 m). The control
    polygon's idea of a tangent is wrong exactly where it matters - at a corner
    entry, where a 60 m straight meets a 3 m step and the three-point estimate
    is dragged toward whichever neighbour is nearer.

    Central difference over +-`half_m` of arc, which on a 1 m curve is +-2
    points: short enough to be local, long enough not to read the 0.01 m
    rounding in the stored coordinates as curvature.
    """
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    n = len(x)
    h = max(1, int(round(half_m / max(1e-6, spacing))))
    a = (np.asarray(idx, int) - h) % n
    b = (np.asarray(idx, int) + h) % n
    tx = x[b] - x[a]
    ty = y[b] - y[a]
    d = np.hypot(tx, ty)
    d = np.where(d > 1e-9, d, 1e-9)
    return tx / d, ty / d


def _runs(mask):
    """Start/stop of each run of True in a CLOSED mask, wrap included."""
    n = len(mask)
    if not mask.any():
        return []
    out, i = [], 0
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            out.append((i, j))
            i = j
        else:
            i += 1
    # A run spanning index 0 shows up as two; join them, so one bad corner
    # sitting on the start/finish does not get two control points.
    if len(out) > 1 and out[0][0] == 0 and out[-1][1] == n:
        a0, b0 = out.pop(0)
        a1, _b1 = out.pop()
        out.append((a1, b0 + n))
    return out


def _spread(idx, n, min_gap_pts):
    """Drop control points too close along the lap to the one before them.

    Two handles a metre apart are not a finer edit. The span between them is
    short, so the three-point tangent estimate across it is dominated by that
    span and means nothing, and dragging either one puts a spike in the curve
    instead of a correction. Measured: a pair 1.9 m apart on the testbed gave
    a drag gain of 2.6 - the curve moved 12 m for a 4.7 m drag - where every
    well-spaced handle moves it 1.00.

    Index 0 always survives: it is s = 0.
    """
    idx = sorted(int(i) % n for i in idx)
    if not idx:
        return np.zeros(0, dtype=int)
    keep = [idx[0]]
    for i in idx[1:]:
        if i - keep[-1] >= min_gap_pts:
            keep.append(i)
    # The loop closes, so the last point has to clear index 0 as well.
    while len(keep) > 2 and (n - keep[-1]) + keep[0] < min_gap_pts:
        keep.pop()
    return np.array(keep, dtype=int)


def derive(track, target_m=0.25, tol=None, rounds=10,
           min_gap_m=MIN_HANDLE_GAP_M):
    """Control points that reproduce this track's centreline within target_m.

    Returns (idx, px, py, tx, ty, dev_max, dev_rms).

    RDP gives the first set; then each pass renormalises, finds every stretch
    still further than `target_m` from the original, and inserts a control
    point at the worst spot in each. Whole stretches at once, not the single
    worst point, so one pass fixes every corner and the loop converges in two
    or three rather than fifty.

    `target_m` defaults to a quarter of a metre - a quarter of the point
    spacing, and well inside the +-0.5 m nearest-vertex quantisation the
    projection already has. No two control points are left closer than
    `min_gap_m` along the lap, because a close pair is what makes a drag
    behave unpredictably; see _spread(). Index 0 survives untouched: it is
    s = 0, the anchor every reference lap and sector boundary is measured from.
    """
    if tol is None:
        tol = max(0.1, 2.0 * target_m)
    n = len(track.x)
    gap_pts = max(2, int(round(min_gap_m / max(1e-6, track.spacing))))
    idx = _spread(control_points(track.x, track.y, tol), n, gap_pts)
    dev = None
    for _r in range(max(1, rounds)):
        tx, ty = curve_tangents(track.x, track.y, idx, track.spacing)
        x, y, _L = renormalise(track.x[idx], track.y[idx], tx, ty,
                               spacing=track.spacing)
        dev = deviation_profile(track.x, track.y, x, y)
        if not np.isfinite(dev).any() or dev.max() <= target_m:
            break
        add = []
        for a, b in _runs(dev > target_m):
            seg = dev.take(np.arange(a, b), mode="wrap")
            k = int((a + int(np.argmax(seg))) % len(dev))
            # Refusing a crowded one here rather than pruning afterwards: a
            # prune would drop the point this pass just added and the loop
            # would add it again for ever.
            d = np.abs(idx - k)
            if np.minimum(d, n - d).min() >= gap_pts:
                add.append(k)
        grown = np.array(sorted(set(idx.tolist()) | set(add)), dtype=int)
        if len(grown) == len(idx):
            break                      # nothing more may be added; this is as
        idx = grown                    # close as this curve gets
    tx, ty = curve_tangents(track.x, track.y, idx, track.spacing)
    d_max = float(np.nanmax(dev)) if dev is not None else float("nan")
    d_rms = (float(np.sqrt(np.nanmean(dev ** 2)))
             if dev is not None else float("nan"))
    return idx, track.x[idx].copy(), track.y[idx].copy(), tx, ty, d_max, d_rms


def renormalise(px, py, tx=None, ty=None, spacing=1.0, step=DENSE_STEP_M):
    """The edited curve, back to uniform `spacing` points by arc length.

    Through fetch_track.resample_closed(), deliberately: that is the function
    that spaced every other centreline in this project, so a hand-corrected
    track is the same kind of object as a fetched one and nothing downstream
    needs to know the difference.

    The length returned is measured on the RESAMPLED points, not on the dense
    curve they came from - the same choice reanchor() makes, so `length_m` and
    `s[-1] + spacing` always agree.
    """
    dx, dy = spline(px, py, tx, ty, step)
    rx, ry, _dense_len = ft.resample_closed(dx, dy, spacing)
    seg = np.hypot(np.diff(np.append(rx, rx[0])), np.diff(np.append(ry, ry[0])))
    return rx, ry, float(seg.sum())


# ------------------------------------------------------------------- measuring
def deviation_profile(x0, y0, x1, y1, chunk=256):
    """Distance from every point of the OLD curve to the nearest point of the
    new one - nearest point on a SEGMENT, not the nearest vertex, so a coarse
    curve is not flattered by the half-spacing its own vertices would hide.

    Chunked: the full cross-distance matrix for two 5000-point loops is 200 MB,
    and this runs on every drag.
    """
    x0 = np.asarray(x0, float)
    y0 = np.asarray(y0, float)
    x1 = np.asarray(x1, float)
    y1 = np.asarray(y1, float)
    if len(x1) < 2 or len(x0) == 0:
        return np.full(len(x0), np.nan)
    ax, ay = x1, y1
    ex, ey = np.roll(x1, -1) - ax, np.roll(y1, -1) - ay
    elen = np.maximum(ex * ex + ey * ey, 1e-12)
    best = np.empty(len(x0))
    for a in range(0, len(x0), chunk):
        b = min(a + chunk, len(x0))
        qx = x0[a:b, None]
        qy = y0[a:b, None]
        t = ((qx - ax[None, :]) * ex[None, :]
             + (qy - ay[None, :]) * ey[None, :]) / elen[None, :]
        np.clip(t, 0.0, 1.0, out=t)
        dx = qx - (ax[None, :] + t * ex[None, :])
        dy = qy - (ay[None, :] + t * ey[None, :])
        best[a:b] = np.sqrt(np.min(dx * dx + dy * dy, axis=1))
    return best


def deviation(x0, y0, x1, y1, chunk=256):
    """(max_m, rms_m, at_index) of deviation_profile()."""
    best = deviation_profile(x0, y0, x1, y1, chunk)
    if not np.isfinite(best).any():
        return float("nan"), float("nan"), 0
    k = int(np.nanargmax(best))
    return float(best[k]), float(np.sqrt(np.nanmean(best ** 2))), k


def geometry_shift(track, x, y):
    """Where the edited curve differs from the track's own, in its own frame.

    The number that decides whether reference laps for this venue still mean
    anything. analysis.anchor_moved_m() cannot answer it: that measures where
    s = 0 went, and s = 0 can sit exactly where it always did while the curve
    under it moves metres.
    """
    return deviation(track.x, track.y, x, y)


# ----------------------------------------------------------- a venue from none
def drawn_track_data(name, lats, lons, controls, attribution,
                     sf_lat=None, sf_lon=None, spacing=1.0):
    """A complete track dict for a centreline traced from nothing.

    The dense spline samples go in; what comes out is the same shape of object
    fetch_track produces for a circuit it found in OpenStreetMap, because it
    goes through the same builder - origin at the mean of the points, uniform
    arc-length spacing, `s` from the geometry.

    Smoothing is OFF. The curve came from a spline through control points and
    is already C1; a Gaussian pass over it would cut every corner for nothing.

    The provenance is corrected rather than inherited: build_track() credits
    OpenStreetMap because until now everything that called it came from
    OpenStreetMap. A traced centreline did not, and a file claiming ODbL
    geometry it does not contain would be wrong in both directions - it
    misstates the licence and it hides that the curve is somebody's estimate
    off an aerial photograph.
    """
    d = ft.build_track(name, lats, lons, "traced by hand over map imagery",
                       spacing, 0.0, sf_lat=sf_lat, sf_lon=sf_lon)
    d["attribution"] = "Traced by hand over imagery. %s" % attribution
    d["smoothing_sigma_m"] = 0.0
    # build_track() reports the length of the DENSE curve it was handed, not
    # of the 1 m points it produced, so `length_m` and `s[-1] + spacing`
    # disagree by a little in every track this project has ever fetched.
    # Harmless there and not worth changing under fetch_track.py; recomputed
    # here so a traced venue is at least self-consistent, the same way
    # reanchor() and track_data() are.
    seg = np.hypot(np.diff(np.append(d["x"], d["x"][0])),
                   np.diff(np.append(d["y"], d["y"][0])))
    d["length_m"] = round(float(seg.sum()), 2)
    d["s"] = [round(float(v), 2)
              for v in np.concatenate([[0.0], np.cumsum(seg)[:-1]])]
    d["hand_drawn"] = datetime.datetime.now().isoformat(timespec="seconds")
    d["hand_edit_controls"] = int(controls)
    # The one number that says how much to trust it. A traced centreline is as
    # accurate as the imagery is registered and as steady as the hand that
    # drew it, and neither is knowable from the file - so say what it is.
    d["geometry_note"] = ("traced over aerial imagery, not surveyed and not "
                          "from a driven lap: good for lap timing, which only "
                          "needs a stable curve, not a correct one")
    return d


# ------------------------------------------------------------------- committing
def track_data(track, x, y, length, controls, tol=None, note=None):
    """A track dict for an edited centreline, keeping every other field.

    Built off `track.data` rather than from the attributes, for the reason
    Track.save() gives: source, attribution, smoothing and reversed_from are
    not modelled here and reconstructing the dict would drop all of them.
    """
    d = dict(track.data)
    lat, lon = ft.to_geodetic(x, y, track.lat0, track.lon0)
    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    d["length_m"] = round(float(length), 2)
    d["count"] = int(len(x))
    d["lat"] = [round(float(v), 7) for v in lat]
    d["lon"] = [round(float(v), 7) for v in lon]
    d["x"] = [round(float(v), 2) for v in x]
    d["y"] = [round(float(v), 2) for v in y]
    d["s"] = [round(float(v), 2) for v in s]
    d["edited"] = datetime.datetime.now().isoformat(timespec="seconds")
    # Said in the file, because "where did this geometry come from" is the
    # first question anyone asks of a track that disagrees with the map.
    d["hand_edited"] = datetime.datetime.now().isoformat(timespec="seconds")
    d["hand_edit_controls"] = int(controls)
    if tol is not None:
        d["hand_edit_tolerance_m"] = round(float(tol), 3)
    src = str(d.get("source", "")) or "unknown"
    if "hand-corrected" not in src:
        d["source"] = src + " (hand-corrected in the Track Editor)"
    if note:
        d["hand_edit_note"] = note
    # NOT re-smoothed, and the file should not claim otherwise: the spline is
    # already C1 and a second pass of the Gaussian would cut every corner
    # again. Same reason reverse_track() leaves it alone.
    return d
