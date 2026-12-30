// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos

/** A position and speed from one source. */
class Fix(val lat: Double, val lon: Double, val mph: Double)

/** A finished lap in ms; a sector is 0 if it was not driven whole. [record]: it may be a best (lap-counting.md). */
class LapDone(val number: Int, val ms: Long, val sectors: LongArray, val record: Boolean)

/** What the dash shows of the lap timing; null = not known. Times in seconds. */
class LapView(
    val track: String?, val lap: Int?, val lastLap: Double?, val elapsed: Double?,
    /** Metres into the lap. */
    val distance: Double?,
    /** Against the reference, + is slower. */
    val delta: Double?,
    val sectors: Sectors?,
) {
    companion object { val NONE = LapView(null, null, null, null, null, null, null) }
}

/**
 * The car's lap timing: `lapEngine()`, `lapBegin()` and `lapComplete()` in the
 * sketch. The rules are in lap-counting.md; change them there, in the sketch, in
 * `gui/laptiming.py` and here together.
 *
 * All tracks are held at once, each with its own reference in [refs] by name.
 * [onRef] is told of a lap that became its track's reference, [onLap] of every
 * lap counted. Not thread safe.
 */
class LapEngine(
    private val tracks: List<TrackFile>, refs: Map<String, RefLap> = emptyMap(),
    private val onRef: (RefLap) -> Unit = {}, private val onLap: (LapDone) -> Unit = {},
    /** Its own laps may become the reference. */
    private val learn: Boolean = true,
) {
    private val refs = HashMap(refs)

    private class Line { var along = 0.0; var ms = 0L; var known = false; var pending = 0L }
    private val lines = tracks.map { Line() }

    // ---- the lap being driven ----
    var track: TrackFile? = null; private set
    private var settled = false                 // a full lap has confirmed the track
    /** When the lap being driven began. */
    var startMs = 0L; private set
    private var dist = 0.0
    private var elapsedMs = 0L
    private var armed = false
    private var atLine = false
    private var startClean = false
    private var fromLine = false                // since the last new session
    private var lost = false
    private var seen = 0                        // bit 0: 20-45 % round, bit 1: then 55-80 %
    private val profile = IntArray(RefLap.MAX_POINTS)
    private var profileSize = 0
    private val sectorAt = arrayOfNulls<Long>(2)
    private var sectorPrev: Pair<Double, Long>? = null

    // ---- the session ----
    var laps = 0; private set
    private var lastMs = 0L
    private var bestMs = 0L
    private val bestSector = LongArray(3)
    private val lastSector = LongArray(3)
    private val lastMark = IntArray(3)

    // ---- the fixes ----
    private class Raw(val ms: Long, val at: Fix)
    private var raw: Raw? = null
    private var badRun = 0
    private var fusedOn = false
    private var fusedPrev: Fix? = null
    private var mph = 0.0
    private var lastV = 0.0
    private var fixMs = 0L
    private var place: Int? = null
    private var placeMs = 0L

    private val bounds get() = track?.let { it.sectors ?: refs[it.name]?.sectors }

    /**
     * One GPS fix taken at [now], in ms on any one clock. [fused] is a filter's
     * estimate for the same moment: used while it agrees with [gps], ignored
     * otherwise, so the timing is never worse than the receiver alone.
     */
    fun fix(now: Long, gps: Fix, fused: Fix? = null) {
        val before = raw
        if (before != null && now <= before.ms) {
            if (before.ms - now < CLOCK_BACK_MS) return     // the same fix again
            restartClock()
        }
        var prev = raw?.at
        raw?.let {
            val dt = (now - it.ms) / 1000.0
            if (dt < 10 && apart(it.at, gps) > MAX_MPH * MPS * dt + 15) {
                // A few impossible fixes are spikes; a run of them means the first one was.
                if (++badRun < BAD_RUN) return
                prev = null
            }
        }
        badRun = 0
        raw = Raw(now, gps)

        val use = choose(gps, fused, prev)
        val last = fixMs
        val v = saneSpeed(use.mph, now)
        // Position lost while driving may have hidden any part of the lap. Not when parked.
        if (last != 0L && now - last > GAP_MS && maxOf(lastV, v) >= RECORD_MPH) {
            lost = true; armed = true; atLine = false
        }
        lastV = v
        fixMs = now
        val on = locate(now, use)
        if (!on && last != 0L && v > MIN_MPH && now - last < 2000) dist += v * MPS * (now - last) / 1000
        elapsedMs = now - startMs
        track?.let {
            if (dist > ARM_M && dist < it.length - ARM_M) { armed = true; atLine = false }
            if (on) {
                val part = dist / it.length
                if (part > 0.20 && part < 0.45) seen = seen or 1
                if (part > 0.55 && part < 0.80 && seen and 1 != 0) seen = seen or 2
            }
        }
        if (track == null) settled = false
        for (i in tracks.indices) testLine(tracks[i], lines[i], now, use, v)

        track?.let {
            elapsedMs = now - startMs
            val i = (dist / RefLap.STEP_M).toInt()
            if (i < profile.size) {
                profile[i] = (elapsedMs / 10).coerceIn(0, 65535).toInt()
                if (i >= profileSize) profileSize = i + 1
            }
            sectorUpdate()
        }
    }

    private fun apart(a: Fix, b: Fix): Double {
        val (mLat, mLon) = metresPerDegree(b.lat)
        return Math.hypot((b.lat - a.lat) * mLat, (b.lon - a.lon) * mLon)
    }

    /** The fused fix if it can be believed. Changing source must not look like crossing a line. */
    private fun choose(gps: Fix, fused: Fix?, prevGps: Fix?): Fix {
        val want = fused != null && apart(fused, gps) < if (fusedOn) FUSED_M else FUSED_M * 0.6
        if (want != fusedOn) {
            val p = if (want) fusedPrev else prevGps
            for ((t, l) in tracks.zip(lines)) {
                if (p == null) l.known = false
                else if (l.known) l.along = t.fromLine(p.lat, p.lon).first
            }
            fusedOn = want
        }
        fusedPrev = fused.takeIf { want }
        if (!want) return gps
        return Fix(fused!!.lat, fused.lon, if (abs(fused.mph - gps.mph) < FUSED_MPH) fused.mph else gps.mph)
    }

    private fun saneSpeed(v: Double, now: Long): Double {
        val dt = (now - fixMs) / 1000.0
        if (!(v >= 0) || v > MAX_MPH) return mph
        mph = if (fixMs != 0L && dt < 2) v.coerceIn(mph - SLEW_MPH_S * dt, mph + SLEW_MPH_S * dt) else v
        return mph
    }

    /** Sets [dist] from the centreline; false if the car is not on it. */
    private fun locate(now: Long, at: Fix): Boolean {
        val t = track ?: return false
        if (now - placeMs > 500) place = null       // further than the search window by now
        placeMs = now
        val p = t.project(at.lat, at.lon, place)
        place = p.index
        if (p.aside > ASIDE_M) return false
        val d = t.intoLap(p.s)
        // Just crossed and drifted back: the start of this lap, not its end.
        dist = if (atLine && d > t.length - ARM_M) 0.0 else d
        return true
    }

    private fun testLine(t: TrackFile, l: Line, now: Long, at: Fix, v: Double) {
        val own = track
        // Until a full lap, the same tarmac driven the other way may still replace the track.
        val candidate = own == null || (t !== own && !settled && cos((t.heading - own.heading) * PI / 180) < 0)
        if (t !== own && !candidate) { l.known = false; l.pending = 0; return }
        val (along, aside) = t.fromLine(at.lat, at.lon)
        val within = abs(aside) < t.halfWidth
        if (t === own && along * along + aside * aside > ARM_M * ARM_M) { armed = true; atLine = false }
        if (l.known) {
            val crossed = l.along < 0 && along >= 0 && within
            val span = along - l.along
            val at0 = if (crossed && span > 1e-6) l.ms + (-l.along / span * (now - l.ms) + 0.5).toLong() else now
            val clean = v >= RECORD_MPH && now - l.ms <= CROSS_GAP_MS
            if (candidate) {
                if (crossed) l.pending = at0 else if (along < 0) l.pending = 0
                if (crossed && v > MIN_MPH) detected(t, l, at0, clean)
                else if (l.pending != 0L && !crossed && within && along < 50 && along > l.along && v >= RECORD_MPH)
                    detected(t, l, l.pending, false)
            } else if (crossed) {
                if (armed) complete(at0, clean) else if (!settled) begin(at0, clean)
            }
        }
        l.along = along; l.ms = now; l.known = true
    }

    private fun detected(t: TrackFile, l: Line, ms: Long, clean: Boolean) {
        if (t !== track) { clearSession(); place = null }
        track = t
        l.pending = 0
        begin(ms, clean)
    }

    private fun begin(ms: Long, clean: Boolean) {
        fromLine = true
        startClean = clean
        armed = false; atLine = true; lost = false
        seen = 0
        sectorAt.fill(null)
        sectorPrev = null
        startMs = ms
        dist = 0.0
        elapsedMs = 0
        profile.fill(0)
        profileSize = 0
    }

    private fun complete(now: Long, endClean: Boolean) {
        val t = track ?: return
        val full = seen == 3
        val record = full && startClean && endClean
        val ms = now - startMs
        if (ms >= RefLap.MIN_LAP_MS && profileSize > 0) {
            val was = refs[t.name]
            val ref = was?.split(bounds)
            val c1 = sectorAt[0]; val c2 = sectorAt[1]
            val sec = longArrayOf(c1 ?: 0, if (c1 != null && c2 != null && c2 >= c1) c2 - c1 else 0,
                if (c2 != null && ms >= c2) ms - c2 else 0)
            laps++
            lastMs = ms
            for (i in 0..2) {
                lastSector[i] = if (fromLine) sec[i] else 0
                val ok = full && (i > 0 || startClean) && (i < 2 || endClean)
                lastMark[i] = if (ok) mark(lastSector[i], ref?.get(i), bestSector[i]) else 0
                if (ok && lastSector[i] > 0 && (bestSector[i] == 0L || lastSector[i] < bestSector[i])) bestSector[i] = lastSector[i]
            }
            if (record && fromLine && (bestMs == 0L || ms < bestMs)) bestMs = ms
            if (full) settled = true
            onLap(LapDone(laps, ms, sec, record))
            if (learn && record && (was == null || ms < was.lapMs)) {
                val new = RefLap(t.name, ms, profile.copyOf(profileSize), bounds)
                refs[t.name] = new
                onRef(new)
            }
        }
        begin(now, endClean)
    }

    /** When the lap passed each sector's start, between the two fixes around it. */
    private fun sectorUpdate() {
        val b = bounds ?: return
        sectorPrev?.let { (d0, ms0) ->
            for ((i, at) in listOf(b.first, b.second).withIndex())
                if (sectorAt[i] == null && d0 < at && dist >= at)
                    sectorAt[i] = ms0 + ((at - d0) / (dist - d0) * (elapsedMs - ms0) + 0.5).toLong()
        }
        sectorPrev = dist to elapsedMs
    }

    /** 2 = beat the reference, in tenths as shown; 1 = the session's fastest. */
    private fun mark(ms: Long, ref: Long?, best: Long) = when {
        ms == 0L -> 0
        ref != null && (ms + 50) / 100 < (ref + 50) / 100 -> 2
        best == 0L || ms <= best -> 1
        else -> 0
    }

    private fun clearSession() {
        bestMs = 0
        bestSector.fill(0); lastSector.fill(0); lastMark.fill(0)
    }

    fun reference(r: RefLap) { refs[r.track] = r }

    /** The bests start again; the lap in progress still counts, but not towards them. */
    fun newSession() {
        clearSession()
        fromLine = false
    }

    /** The clock went back: another source, or midnight. The lap in progress is given up, the bests are not. */
    private fun restartClock() {
        track = null
        settled = false
        fromLine = false
        raw = null; fixMs = 0; placeMs = 0; place = null; badRun = 0; lastV = 0.0
        fusedOn = false; fusedPrev = null
        for (l in lines) { l.known = false; l.pending = 0 }
    }

    fun view(): LapView {
        val t = track
        val b = bounds
        val ref = t?.let { refs[it.name] }
        val refSec = ref?.split(b)
        val now = lastSector.copyOf()
        val marks = lastMark.copyOf()
        var running: Int? = null
        if (t != null && b != null && fromLine) {
            val a = sectorAt[0]; val c = sectorAt[1]
            running = if (c != null) 2 else if (a != null) 1 else 0
            if (running >= 1) now[0] = a ?: 0
            if (running == 2) now[1] = if (a != null) c!! - a else 0
            for (i in 0 until running) marks[i] = if (i > 0 || startClean) mark(now[i], refSec?.get(i), bestSector[i]) else 0
        }
        fun s(ms: Long?) = ms?.takeIf { it > 0 }?.let { it / 1000.0 }
        return LapView(t?.name, laps, s(lastMs), t?.let { elapsedMs / 1000.0 }, t?.let { dist },
            if (t != null && ref != null) deltaTo(ref) else null,
            Sectors(running, List(3) { s(refSec?.get(it)) }, now.map { s(it) }, marks.toList(),
                s(ref?.lapMs), s(bestMs), if (bestSector.all { it > 0 }) s(bestSector.sum()) else null))
    }

    /** Each point is the time at its far edge, so interpolate, or the delta is a sawtooth. */
    private fun deltaTo(ref: RefLap): Double {
        val bin = dist / RefLap.STEP_M
        val i = bin.toInt().coerceAtMost(ref.points.size - 1)
        val far = ref.points[i] / 100.0
        val near = if (i == 0) 0.0 else ref.points[i - 1] / 100.0
        val there = if (i > 0 && near <= 0) far else near + (far - near) * (bin - i).coerceIn(0.0, 1.0)
        return elapsedMs / 1000.0 - there
    }

    private companion object {
        const val MPS = 0.44704
        const val ARM_M = 100.0
        const val RECORD_MPH = 5.0
        const val MIN_MPH = 3.0
        const val GAP_MS = 2000L
        const val CROSS_GAP_MS = 500L
        const val ASIDE_M = 50.0
        const val MAX_MPH = 200.0
        const val SLEW_MPH_S = 80.0
        const val BAD_RUN = 5
        const val FUSED_M = 25.0
        const val FUSED_MPH = 44.7
        /** Going back less than this is a repeat or out of order, not a new clock. */
        const val CLOCK_BACK_MS = 5000L
    }
}
