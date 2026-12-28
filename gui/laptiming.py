# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Arc-length lap timing: position -> distance-into-lap -> lap and sector times.

The reference curve comes from fetch_track.py (tracks/<name>.json). Every fix is
projected onto it to get `s`, distance into the lap. Lap and sector boundaries are
then just thresholds on `s`, and the crossing time is interpolated between the two
bracketing samples rather than snapped to the nearest one.

That interpolation is the whole game. Snapping to the nearest sample costs
v * dt / 2 of error - at 40 m/s with a 1 Hz GPS that is +/-500 ms, which is useless.
Interpolating reduces the error to roughly (along-track position error / speed),
about 25 ms per metre of GPS error at racing speed.

Nothing here needs the reference curve to be geodetically correct. Lap deltas
compare two laps projected onto the SAME curve, so curve error is common to both
and cancels; it only has to be stable and smooth.

This is NOT the detector the car runs. The car crosses a start/finish LINE -
`along` going negative to positive within the line's half-width - and the Track
Editor emulates that, because its job is to predict what the car will do. Two
different detectors on one lap is fine, and they agree to 0.06 s on every log
in sample_logs; what is not fine is the two disagreeing about how many laps
there were, which they did until the GATES were matched to the firmware's:
start_line_events() below holds them, for both tabs. Change it and change
lapEngine() too, or the pit wall and the car will tell the driver different
things. The rules are written out in lap-counting.md.
"""

import datetime
import json
import math
import os

import numpy as np

import paths

# Tracks are master data, kept with the project. Reads still search the
# per-user directory first, because a read-only packaged install has nowhere
# else to put an edit - but nothing writes there unless this one is read-only.
TRACK_DIR = os.path.join(paths.bundle_dir(), "tracks")


def metres_per_degree(lat_deg):
    """Local metres per degree, matching fetch_track.py exactly."""
    phi = math.radians(lat_deg)
    m_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return m_lat, m_lon


class Track:
    """A closed centreline with uniform spacing and cumulative arc length."""

    def __init__(self, data, path=None):
        self.name = data.get("name", "track")
        self.lat0 = data["origin"]["lat"]
        self.lon0 = data["origin"]["lon"]
        self.x = np.asarray(data["x"], float)
        self.y = np.asarray(data["y"], float)
        self.s = np.asarray(data["s"], float)
        self.length = float(data["length_m"])
        self.lat = np.asarray(data["lat"], float)
        self.lon = np.asarray(data["lon"], float)
        self.spacing = float(data.get("spacing_m", 1.0))
        # The whole file and where it came from, so save() can rewrite it
        # without losing the fields this class does not model (source,
        # attribution, smoothing, reversed_from...). Reconstructing the dict
        # from the attributes instead silently dropped all of them.
        self.data = data
        self.path = path
        self._self_approach = None

        # THE START/FINISH LINE AND THE SECTORS LIVE IN THE FILE.
        #
        # Both used to be re-derived on every load - the bearing from the
        # centreline tangent, the sectors as thirds - which meant an edit in the
        # Track Editor survived exactly until the next time a track was
        # selected, and no other tab ever saw it. They are properties of the
        # venue, not of whoever happens to be looking at it, so they belong
        # here and everything reads them from here.
        sf = data.get("start_finish") or {}
        self.start_finish = None
        if "lat" in sf and "lon" in sf and "heading_deg" in sf:
            self.start_finish = {
                "lat": float(sf["lat"]),
                "lon": float(sf["lon"]),
                "heading_deg": float(sf["heading_deg"]) % 360.0,
                "half_width_m": float(sf.get("half_width_m", 25.0)),
            }
        # Sector boundaries as distances into the lap. Index 0 is always the
        # start/finish (s = 0); set_sectors() replaces the rest.
        saved = data.get("sectors_m") or []
        self.sectors = [0.0]
        if saved:
            self.set_sectors(saved)

    def min_self_approach(self):
        """Closest the centreline comes to itself, ignoring nearby-along-lap pairs.

        This is the hard limit on the projection search window: if the window is
        wider than half this, a noisy fix can snap onto the wrong leg where the
        track doubles back, and `s` jumps by hundreds of metres. Measured 31 m on
        the testbed loop and 57 m at Chuckwalla.
        """
        if self._self_approach is not None:
            return self._self_approach
        n = len(self.x)
        step = max(1, n // 1200)                 # keep the O(n^2) bounded
        xs, ys = self.x[::step], self.y[::step]
        m = len(xs)
        d = np.hypot(xs[:, None] - xs[None, :], ys[:, None] - ys[None, :])
        idx = np.arange(m)
        along = np.minimum(np.abs(idx[:, None] - idx[None, :]),
                           m - np.abs(idx[:, None] - idx[None, :]))
        far = along > max(3, int(60.0 / (self.spacing * step)))
        self._self_approach = float(d[far].min()) if far.any() else float("inf")
        return self._self_approach

    @classmethod
    def load(cls, name_or_path):
        path = name_or_path
        if not os.path.exists(path):
            path = paths.find("tracks", f"{name_or_path}.json")
        if not path or not os.path.exists(path):
            raise FileNotFoundError(f"no track named {name_or_path!r}")
        with open(path) as fh:
            return cls(json.load(fh), path=path)

    def save(self, path=None):
        """Write the file back, keeping every field this class does not model.

        Prefers the file it was LOADED from, so an edit lands where the user
        will look for it, then the master tracks directory beside the source.
        The per-user directory is the last resort and exists only for a
        packaged install whose program directory is read-only: a correction
        written there is invisible to the project and silently shadows the file
        it was meant to replace.

        Written through a temporary file and renamed. A half-written centreline
        is not a smaller track, it is a parse error at the next launch.
        """
        d = dict(self.data)
        d["name"] = self.name
        if self.start_finish:
            d["start_finish"] = dict(self.start_finish)
        bounds = [round(float(v), 2) for v in self.sectors if v > 0.0]
        d["sectors_m"] = bounds
        d["edited"] = datetime.datetime.now().isoformat(timespec="seconds")

        targets = []
        if path:
            targets.append(path)
        else:
            if self.path:
                targets.append(self.path)
            targets.append(os.path.join(paths.master_dir("tracks"),
                                        f"{self.name}.json"))
        last = None
        for t in targets:
            try:
                os.makedirs(os.path.dirname(t), exist_ok=True)
                tmp = f"{t}.{os.getpid()}.part"
                with open(tmp, "w") as fh:
                    json.dump(d, fh)
                os.replace(tmp, t)
                self.data = d
                self.path = t
                return t
            except OSError as exc:
                last = exc
        raise OSError(f"could not write {self.name}: {last}")

    @staticmethod
    def available():
        return sorted(f[:-5] for f in paths.list_names("tracks", ".json"))

    def enu(self, lats, lons):
        """Geodetic -> the track's local metric frame."""
        m_lat, m_lon = metres_per_degree(self.lat0)
        return ((np.asarray(lons, float) - self.lon0) * m_lon,
                (np.asarray(lats, float) - self.lat0) * m_lat)

    def set_sectors(self, s_values):
        """Sector boundaries in metres into the lap; s=0 is always included.

        A boundary AT the start/finish is dropped rather than kept as a
        zero-length first sector: `sectors_m` from a file holds only the
        internal boundaries, and 0.0 is already index 0.
        """
        vals = sorted({0.0} | {float(v) % self.length for v in s_values
                               if float(v) % self.length > 0.0})
        self.sectors = vals

    def sector_bounds(self):
        """Just the internal boundaries, which is what the car's SEC takes."""
        return [v for v in self.sectors if v > 0.0]

    def sector_points(self):
        """(lat, lon) of each sector boundary, for drawing on a map."""
        idx = [int(round(v / self.spacing)) % len(self.x) for v in self.sectors]
        return [(self.lat[i], self.lon[i]) for i in idx]

    def s_at_latlon(self, lat, lon):
        x, y = self.enu([lat], [lon])
        i = int(np.argmin((self.x - x[0]) ** 2 + (self.y - y[0]) ** 2))
        return float(self.s[i])


def project(track, px, py, window_m=None):
    """Distance into the lap for each point, plus lateral offset from the line.

    Walks the trace in order and only searches near the previous match. A global
    nearest-point search breaks wherever the track passes close to itself - the
    pit lane beside the main straight, or the testbed loop whose legs come within
    31 m - because `s` jumps to the wrong leg and the lap time explodes. The
    window is seeded from the previous position, so continuity does the
    disambiguating.

    Continuity can still be lost, and then it has to be recovered rather than
    trusted: see `lost_m` below.

    Returns (s, lateral, valid).
    """
    n = len(track.x)
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    s_out = np.full(len(px), np.nan)
    lat_out = np.full(len(px), np.nan)
    valid = np.isfinite(px) & np.isfinite(py)

    # The window must be comfortably narrower than half the distance at which
    # the track approaches itself, or noise snaps `s` onto the wrong leg. A
    # fixed 40 m default did exactly that on the testbed loop (31 m approach):
    # lap times came out seconds wrong and a phantom 4th lap appeared, while the
    # noise-free case was accurate to 2.5 ms - so the symptom only shows up with
    # realistic data.
    #
    # It also has to be wider than the car moves between samples, which is
    # v * dt: 1.5 m at 40 Hz and 60 m/s, but 60 m at 1 Hz. At low sample rates
    # on a tight course those two requirements genuinely conflict; pass
    # window_m explicitly if you hit that.
    if window_m is None:
        window_m = max(8.0, min(40.0, 0.4 * track.min_self_approach()))
    half = max(4, int(window_m / track.spacing))

    # How far the matched point may sit from the fix before the window's own
    # answer is suspect. A tight corner taken wide puts a RIDGE in the
    # distance-against-s profile, and a window narrow enough to survive the
    # self-approach test cannot climb over it: the match stays trapped behind
    # the corner. That is not merely inaccurate - the trapped leg can run the
    # other way, so `s` then travels BACKWARDS through the start/finish and a
    # lap goes missing with nothing to show it did.
    #
    # Measured on TLM002 at the testbed, which cuts a 120-degree street corner
    # 20 m wide: the match sat at s = 441 for 43 s while the car ran 420 ->
    # 670 -> 130, and Lap Analysis reported 2 laps where the Track Editor found
    # 3 (1:31 was the one that vanished).
    #
    # The threshold is what makes this a recovery and not a return to the
    # global search this window exists to replace: a neighbouring leg is
    # nearer than the self-approach, so it can never be the thing found here.
    lost_m = max(25.0, 2.0 * window_m)
    stride = max(1, n // 1200)          # a rescan is O(n); keep it bounded
    reseeds = 0

    last = None
    for k in range(len(px)):
        if not valid[k]:
            last = None             # a gap invalidates continuity
            continue
        if last is None:
            d2 = (track.x - px[k]) ** 2 + (track.y - py[k]) ** 2
            i = int(np.argmin(d2))
        else:
            idx = (np.arange(last - half, last + half + 1)) % n
            d2 = (track.x[idx] - px[k]) ** 2 + (track.y[idx] - py[k]) ** 2
            i = int(idx[int(np.argmin(d2))])
            if d2.min() > lost_m * lost_m:
                # Only when the window is already further out than any track is
                # wide, and only if a look at the whole centreline finds
                # something decisively closer - half the distance or less.
                gd2 = ((track.x[::stride] - px[k]) ** 2
                       + (track.y[::stride] - py[k]) ** 2)
                if gd2.min() < 0.25 * d2.min():
                    i = int(np.argmin(gd2)) * stride
                    reseeds += 1
        last = i

        # Refine within the two adjacent segments so `s` is continuous rather
        # than quantised to the centreline's own 1 m spacing.
        best_s, best_d, best_sign = track.s[i], np.inf, 0.0
        for j in (i - 1, i):
            a, b = j % n, (j + 1) % n
            ax, ay = track.x[a], track.y[a]
            bx, by = track.x[b], track.y[b]
            vx, vy = bx - ax, by - ay
            vv = vx * vx + vy * vy
            if vv <= 0:
                continue
            t = np.clip(((px[k] - ax) * vx + (py[k] - ay) * vy) / vv, 0.0, 1.0)
            cx, cy = ax + t * vx, ay + t * vy
            d = math.hypot(px[k] - cx, py[k] - cy)
            if d < best_d:
                best_d = d
                seg = track.s[b] - track.s[a]
                if seg < -track.length / 2:      # wrap at the seam
                    seg += track.length
                best_s = (track.s[a] + t * seg) % track.length
                # signed lateral: + is left of travel
                best_sign = math.copysign(
                    1.0, vx * (py[k] - ay) - vy * (px[k] - ax))
        s_out[k] = best_s
        lat_out[k] = best_d * best_sign
    project.reseeds = reseeds           # for whoever wants to report it
    return s_out, lat_out, valid


ARM_METRES = 100.0          # the firmware's LAP_ARM_METRES
MIN_LAP_SECONDS = 15.0      # ...and its LAP_MIN_SECONDS
MIN_SPEED_MPH = 3.0         # ...and its LAP_MIN_SPEED_MPH
RECORD_MPH = 5.0            # ...and its LAP_RECORD_MPH
FIX_GAP_S = 2.0             # ...and its LAP_FIX_GAP_MS
CROSS_GAP_S = 0.5           # ...and its LAP_CROSS_GAP_MS


def start_line_events(t, along, within, speed_mph, dist, length, far=None):
    """The car's start/finish rules (lapEngine), for both lap detectors.

    One entry per fix: `along` is the distance past the line, `within` whether
    the car is inside its half-width, `dist` the distance into the lap and
    `length` the lap's (None without a centreline, when `dist` is only distance
    covered). `far` marks fixes more than ARM_METRES from the line in a
    straight line. `speed_mph` None means unknown: every crossing is then taken
    as a fast one.

    The pit box can sit on the line and a parked car's position wanders 3-10 m,
    so a crossing COUNTS, at any speed, only once the car has been ARM_METRES
    from the line both ways round - or has lost its fix while driving. Whether
    the lap may be a best is a separate and stricter question; `clean` and
    `full` answer it.

    Returns a list of dicts: `k` (the fix after the crossing), `t`
    (interpolated), `lap` (it completes a lap, rather than starting the clock),
    `clean` (fast enough to time a record) and `full` (the lap it ends went all
    the way round).
    """
    known = speed_mph is not None
    out = []
    started = armed = at_line = lost = settled = False
    seen = 0
    pend = None
    travelled = 0.0

    def begin(k, tc, lap, clean, full):
        nonlocal started, armed, at_line, lost, seen, pend, travelled
        out.append({"k": k, "t": float(tc), "lap": lap, "clean": clean,
                    "full": full})
        started, at_line = True, True
        armed = lost = False
        seen, pend, travelled = 0, None, 0.0

    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        v = float(speed_mph[k]) if known else math.inf
        v0 = float(speed_mph[k - 1]) if known else math.inf
        if known and dt > FIX_GAP_S and max(v, v0) >= RECORD_MPH:
            lost = armed = True
            at_line = False
        if length is None:
            if known and 0.0 < dt < 2.0 and v > MIN_SPEED_MPH:
                travelled += v * 0.44704 * dt
            if travelled > ARM_METRES:
                armed, at_line = True, False
        elif math.isfinite(dist[k]):
            d = dist[k]
            if at_line and d > length - ARM_METRES:
                d = 0.0                  # drifted back over the line
            if ARM_METRES < d < length - ARM_METRES:
                armed, at_line = True, False
            part = d / length
            if 0.20 < part < 0.45:
                seen |= 1
            if 0.55 < part < 0.80 and seen & 1:
                seen |= 2
        if far is not None and far[k] and started:
            armed, at_line = True, False

        a, b = along[k - 1], along[k]
        crossed = a < 0.0 <= b and bool(within[k])
        tc = t[k - 1] + (-a / (b - a)) * dt if crossed else None
        clean = v >= RECORD_MPH and dt <= CROSS_GAP_S
        if not started:
            if crossed:
                pend = tc
            elif b < 0.0:
                pend = None
            if crossed and v > MIN_SPEED_MPH:
                begin(k, tc, False, clean, False)
            elif (pend is not None and not crossed and within[k]
                  and a < b < 50.0 and v >= RECORD_MPH):
                begin(k, pend, False, False, False)      # pulled away
        elif crossed:
            full = (seen == 3) if length is not None else not lost
            if armed:
                tooshort = tc - out[-1]["t"] < MIN_LAP_SECONDS
                settled = settled or (full and not tooshort)
                begin(k, tc, True, clean, full)
            elif not settled:
                begin(k, tc, False, clean, False)
    return out


def crossings(t, s, length, threshold, min_gap_s=5.0, arm_m=ARM_METRES):
    """Interpolated times at which `s` crosses `threshold` travelling forward.

    For sector boundaries; the start/finish line has start_line_events() above.

    Works on the signed distance to the threshold, wrapped into [-L/2, +L/2). A
    crossing is a sign change from negative to positive; the exact instant is
    linearly interpolated, which is what buys the accuracy (see the module
    docstring).

    A crossing needs `arm_m` of forward progress since the last one. Progress
    is the wrapped difference, so jitter about the threshold cancels instead of
    accumulating and a parked car never arms itself.
    """
    t = np.asarray(t, float)
    s = np.asarray(s, float)
    ok = np.isfinite(s) & np.isfinite(t)
    if ok.sum() < 2:
        return []
    ti, si = t[ok], s[ok]
    d = ((si - threshold + length / 2.0) % length) - length / 2.0
    step = ((np.diff(d) + length / 2.0) % length) - length / 2.0
    prog = np.concatenate([[0.0], np.cumsum(step)])
    out = []
    base = 0.0                     # progress at the last crossing
    armed = False
    last_t = -np.inf
    for k in range(len(d) - 1):
        d1, d2 = d[k], d[k + 1]
        if prog[k] - base >= arm_m:
            armed = True
        if not armed:
            continue
        if d1 < 0 <= d2 and (d2 - d1) < length / 4.0:
            # (d2 - d1) guards against the wrap artefact at the far side
            tc = ti[k] + -d1 / (d2 - d1) * (ti[k + 1] - ti[k])
            if tc - last_t >= min_gap_s:
                out.append(float(tc))
                last_t = tc
                base = prog[k]
                armed = False
    return out


def find_laps(t, s, track, min_lap_s=MIN_LAP_SECONDS, speed_mph=None,
              lateral=None):
    """Split a session into laps with sector splits.

    Returns a list of dicts: number, t_start, t_end, lap_time, sectors[],
    and whether every sector was actually crossed (a lap that re-joins mid-way,
    e.g. out of the pits, is marked incomplete rather than reported as a fast
    lap, which is the classic way bogus records appear). `record` says whether
    the car would let the lap be a best, and `sector_ok` the same per sector.

    `lateral` is the offset project() returns; with it, a pass outside the
    line's half-width (the paddock, a distant pit lane) is not a crossing.

    `min_lap_s` is the car's LAP_MIN_SECONDS, so a boundary this tab accepts is
    one the car would have accepted. It was 10 s here and 15 s in the firmware
    and the Track Editor, which is a disagreement waiting for a short lap to
    expose it.
    """
    t = np.asarray(t, float)
    s = np.asarray(s, float)
    ok = np.isfinite(s) & np.isfinite(t)
    if ok.sum() < 2:
        return []
    L = track.length
    along = ((s[ok] + L / 2.0) % L) - L / 2.0
    # The far side of the lap wraps from +L/2 to -L/2; only near the line is a
    # change of sign a crossing.
    near = np.abs(along) < L / 4.0
    near[1:] &= near[:-1].copy()
    if lateral is not None and track.start_finish:
        near &= (np.abs(np.asarray(lateral, float)[ok])
                 < track.start_finish["half_width_m"])
    v = None if speed_mph is None else np.nan_to_num(
        np.asarray(speed_mph, float)[ok])
    starts = start_line_events(t[ok], along, near, v, s[ok] % L, L)
    if len(starts) < 2:
        return []

    sector_bounds = list(track.sectors[1:]) or []
    sector_times = {b: crossings(t, s, track.length, b, min_gap_s=min_lap_s)
                    for b in sector_bounds}

    laps = []
    e0 = starts[0]
    for e1 in starts[1:]:
        t0, t1 = e0["t"], e1["t"]
        if not e1["lap"] or t1 - t0 < min_lap_s:
            # Too short to be a lap: two crossings in one pass over the line,
            # or a line placed where the circuit crosses itself. The car throws
            # the LAP away and restarts its clock anyway - lapComplete() sets
            # lapStartMs unconditionally - so the next lap is measured from
            # HERE, not from the crossing before it. Keeping the older crossing
            # made Lap Analysis call TLM004's first lap 1:29.110 where the car
            # and the Track Editor both say 1:21.12.
            e0 = e1
            continue
        marks = [t0]
        complete = True
        for b in sector_bounds:
            hit = [x for x in sector_times[b] if t0 < x < t1]
            if len(hit) != 1:
                complete = False
                break
            marks.append(hit[0])
        marks.append(t1)
        secs = [marks[j + 1] - marks[j] for j in range(len(marks) - 1)] \
            if complete else []
        laps.append({
            "number": len(laps) + 1,
            "t_start": t0,
            "t_end": t1,
            "lap_time": t1 - t0,
            "sectors": secs,
            "complete": complete,
            "record": e0["clean"] and e1["clean"] and e1["full"],
            "sector_ok": [e1["full"]
                          and (j > 0 or e0["clean"])
                          and (j < len(marks) - 2 or e1["clean"])
                          for j in range(len(marks) - 1)] if complete else [],
        })
        e0 = e1
    return laps


REF_STEP_M = 10.0          # must match the firmware's REF_STEP_M
REF_MAX_POINTS = 600       # ...and REF_MAX_POINTS


def integrated_distance(t, speed_mph, sel, min_speed_mph=3.0,
                        max_mph=200.0, slew_mph_s=80.0):
    """Distance by integrating ground speed, exactly as lapEngine() does it.

    This is the car's FALLBACK axis, used only where the venue has no
    centreline. The gate, ceiling and slew limit are copied because the car
    holds the last good sample through a NaN or an absurd reading and
    slew-limits the rest - a distance built without those steps would not
    describe the same lap the car would have measured.
    """
    tt = np.asarray(t, float)[sel]
    sp = np.asarray(speed_mph, float)[sel]
    out = np.zeros(len(tt))
    dist = 0.0
    last_good = 0.0
    prev = None
    for i in range(len(tt)):
        v = sp[i]
        if not np.isfinite(v) or v < 0.0 or v > max_mph:
            v = last_good
        elif prev is not None:
            dt = tt[i] - prev
            if 0.0 < dt < 2.0:
                step = slew_mph_s * dt
                v = min(max(v, last_good - step), last_good + step)
        last_good = v
        if prev is not None and v > min_speed_mph:
            dt = tt[i] - prev
            if 0.0 < dt < 2.0:
                dist += v * 0.44704 * dt
        prev = tt[i]
        out[i] = dist
    return out


def reference_profile(t, dist_m, lap, step_m=REF_STEP_M,
                      max_points=REF_MAX_POINTS):
    """Centiseconds of elapsed time at each `step_m` of lap distance.

    This is the array the car keeps as `refBest[]`, so a lap chosen in the GUI
    can become its predictive reference.

    `dist_m` MUST BE THE SAME DISTANCE AXIS THE CAR USES, and since 2026-10-06
    that is centreline arc length where the venue is mapped - pass the
    projection `project()` returns. Where it is not mapped the car falls back to
    integrating ground speed, and `integrated_distance` above reproduces that.

    Getting this wrong does not fail loudly. The two axes disagree by metres
    over a lap - measured at up to 4.11 s of apparent time difference on the
    testbed - and the result is a delta that looks like a driving error.

    Returns (centiseconds array, count) or (None, 0) if the lap is unusable.
    """
    sel = lap_slice(t, lap)
    idx = np.where(sel)[0]
    if len(idx) < 10:
        return None, 0
    tt = np.asarray(t, float)[idx]
    dd = np.asarray(dist_m, float)[idx]
    if not np.isfinite(dd).all():
        good = np.isfinite(dd)
        if good.sum() < 10:
            return None, 0
        tt, dd = tt[good], dd[good]

    # Zero the axis at the start of the lap and unwrap the one place it can go
    # backwards: the start/finish line itself, where arc length returns to 0.
    dd = dd - dd[0]
    dd = np.where(dd < -1.0, dd + np.nanmax(np.abs(dist_m)), dd)

    out = np.zeros(max_points, dtype=np.uint16)
    seen = np.zeros(max_points, dtype=bool)
    count = 0
    t0 = tt[0]
    for k in range(len(tt)):
        i = int(dd[k] / step_m)
        if 0 <= i < max_points:
            cs = (tt[k] - t0) * 100.0
            out[i] = 65535 if cs > 65535 else int(cs)
            seen[i] = True
            if i + 1 > count:
                count = i + 1
    if count < 2:
        return None, 0
    # Forward-fill any bin no sample landed in, which also guarantees the
    # monotonicity the car checks for. A zero left mid-profile would read as
    # "you were at the start/finish line here".
    for i in range(1, count):
        if not seen[i] or out[i] < out[i - 1]:
            out[i] = out[i - 1]
    return out[:count], count


def profile_from_curve(distance_m, elapsed_s, step_m=REF_STEP_M,
                       max_points=REF_MAX_POINTS):
    """The same centisecond profile, from a saved reference lap's curve.

    `reference_profile()` bins raw samples, one per GPS fix. A lap read back out
    of gui/reference_laps has no raw samples - it was resampled onto a fixed
    distance grid on the way to the file - so this interpolates that curve onto
    the car's REF_STEP_M grid instead.

    THE AXIS STILL HAS TO BE THE CAR'S. A saved reference stores `distance_m`
    taken from the centreline projection, which is what the car itself uses
    wherever the venue is mapped; where it is not, the car integrates ground
    speed and the two disagree by metres. The caller is responsible for not
    sending a projected profile to a venue the car has no centreline for -
    see `reference_profile`'s docstring for what that costs.

    Returns (centiseconds array, count) or (None, 0) if the curve is unusable.
    """
    d = np.asarray(distance_m, float)
    e = np.asarray(elapsed_s, float)
    if d.size != e.size or d.size < 3:
        return None, 0
    good = np.isfinite(d) & np.isfinite(e)
    if good.sum() < 3:
        return None, 0
    d, e = d[good], e[good]
    order = np.argsort(d)
    d, e = d[order], e[order]
    # A lap's elapsed time only ever increases with distance. The saved curve
    # comes from np.interp over a sorted axis so it already does, but a file
    # written by an older version - or edited by hand - must not be able to
    # hand the car a profile that goes backwards: the car rejects that at REF
    # END, and it is better to produce a usable profile here than to be
    # refused after sending 40 lines over the radio.
    e = np.maximum.accumulate(e)
    if e[-1] <= 0.0:
        return None, 0

    count = int(np.floor(d[-1] / step_m)) + 1
    count = max(2, min(count, max_points))

    # SAMPLE EACH BIN AT ITS FAR EDGE, because that is the car's convention and
    # the two have to be interchangeable. lapStoreSample() writes
    # refCur[dist/STEP] once per fix, so the last sample to land in a bin wins
    # and the stored value is the elapsed time at the END of that bin;
    # reference_profile() reproduces it by binning raw samples the same way.
    # Sampling at the bin's START instead - the obvious reading of "time at
    # 100 m" - shifts the whole profile by one bin, which at the testbed is
    # 1.1 s on average and 3.95 s at worst. The driver would see that as a
    # delta, not as a units error.
    edge = np.minimum((np.arange(count, dtype=float) + 1.0) * step_m, d[-1])
    cs = np.interp(edge, d, e - e[0]) * 100.0
    cs = np.clip(np.round(cs), 0.0, 65535.0)
    out = np.maximum.accumulate(cs).astype(np.uint16)
    return out, count


def lap_slice(t, lap):
    """Boolean mask selecting one lap's samples."""
    t = np.asarray(t, float)
    return (t >= lap["t_start"]) & (t <= lap["t_end"])


def time_vs_distance(t, s, lap, length, n=500):
    """Elapsed time as a function of distance into the lap, on a fixed grid.

    This is the form deltas need: comparing two laps at the same *distance* is
    meaningful, comparing at the same time is not.
    """
    m = lap_slice(t, lap)
    if m.sum() < 3:
        return None, None
    ts = np.asarray(t, float)[m] - lap["t_start"]
    ss = np.asarray(s, float)[m]

    # Drop non-finite samples BEFORE unwrapping. np.unwrap propagates a NaN
    # through the whole remainder of the array, so one dropped GPS fix used to
    # turn every later value into NaN - np.interp then returned NaN and the
    # delta curve simply stopped at the first bad fix, while the channel plots
    # carried on (connect="finite" just leaves a gap). That is why delta
    # covered a few hundred metres of a lap whose channels covered all of it.
    keep = np.isfinite(ss) & np.isfinite(ts)
    if keep.sum() < 3:
        return None, None
    ts, ss = ts[keep], ss[keep]

    # unwrap so s increases monotonically through the lap
    su = np.unwrap(ss / length * 2 * np.pi) / (2 * np.pi) * length
    su = su - su[0]
    order = np.argsort(su)
    grid = np.linspace(0.0, length, n)
    return grid, np.interp(grid, su[order], ts[order])


def delta_to_reference(grid, lap_t, ref_t):
    """Time gained/lost versus the reference at each distance. + is slower."""
    return np.asarray(lap_t, float) - np.asarray(ref_t, float)


def predicted_lap(grid, partial_t, ref_t, s_now):
    """Projected lap time: elapsed so far + reference's time for what remains."""
    ref_total = float(ref_t[-1])
    i = int(np.clip(np.searchsorted(grid, s_now), 0, len(grid) - 1))
    return float(partial_t[i]) + (ref_total - float(ref_t[i]))


def format_time(seconds):
    """m:ss.mmm, the way lap times are read."""
    if seconds is None or not np.isfinite(seconds):
        return "--:--.---"
    neg = seconds < 0
    seconds = abs(seconds)
    m = int(seconds // 60)
    s = seconds - 60 * m
    out = f"{m}:{s:06.3f}" if m else f"{s:.3f}"
    return ("-" if neg else "") + out


class LiveProjector:
    """Incremental version of project(), for a stream rather than an array.

    Keeps the previous match index so each new fix only searches nearby, which
    is what stops `s` jumping to the wrong leg where the track passes close to
    itself. Same window rule as project(): comfortably under half the track's
    self-approach distance.
    """

    def __init__(self, track, window_m=None):
        self.track = track
        self.n = len(track.x)
        if window_m is None:
            window_m = max(8.0, min(40.0, 0.4 * track.min_self_approach()))
        self.half = max(4, int(window_m / track.spacing))
        self.last = None

    def reset(self):
        self.last = None

    def update(self, lat, lon):
        """Returns distance into the lap for one fix, or NaN if unusable."""
        if lat is None or lon is None or not (np.isfinite(lat) and np.isfinite(lon)):
            self.last = None          # a gap breaks continuity
            return float("nan")
        t = self.track
        x, y = t.enu([lat], [lon])
        px, py = float(x[0]), float(y[0])
        if self.last is None:
            i = int(np.argmin((t.x - px) ** 2 + (t.y - py) ** 2))
        else:
            idx = (np.arange(self.last - self.half, self.last + self.half + 1)) % self.n
            d2 = (t.x[idx] - px) ** 2 + (t.y[idx] - py) ** 2
            i = int(idx[int(np.argmin(d2))])
        self.last = i

        # refine within the adjacent segments so s is continuous
        best_s, best_d = float(t.s[i]), float("inf")
        for j in (i - 1, i):
            a, b = j % self.n, (j + 1) % self.n
            ax, ay = t.x[a], t.y[a]
            vx, vy = t.x[b] - ax, t.y[b] - ay
            vv = vx * vx + vy * vy
            if vv <= 0:
                continue
            u = min(1.0, max(0.0, ((px - ax) * vx + (py - ay) * vy) / vv))
            cx, cy = ax + u * vx, ay + u * vy
            d = math.hypot(px - cx, py - cy)
            if d < best_d:
                best_d = d
                seg = t.s[b] - t.s[a]
                if seg < -t.length / 2:
                    seg += t.length
                best_s = float((t.s[a] + u * seg) % t.length)
        return best_s
