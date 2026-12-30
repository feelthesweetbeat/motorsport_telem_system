// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

/**
 * Laps in two layers. [Ins] knows where the car is now, so its laps and delta show
 * at once. [FixCurve] is a second behind but more exact and needs no calibration,
 * so its laps are the ones that count, for the records and the reference too. A lap
 * shows by the first and is replaced by the second.
 *
 * With positions from the car ([carFix]) those are what counts, and nothing else shows.
 * All times are ms on one clock. Not thread safe.
 */
class PhoneTimer(
    tracks: List<TrackFile>, refs: Map<String, RefLap> = emptyMap(),
    private val onRef: (RefLap) -> Unit = {}, onLap: (LapDone) -> Unit = {},
    /** A lap as first shown, before the exact one. */
    private val onEarly: (LapDone) -> Unit = {},
) {
    private val early = LapEngine(tracks, refs, onLap = { if (!byCar) onEarly(it) }, learn = false)
    private val exact = LapEngine(tracks, refs, onRef = { early.reference(it); onRef(it) }, onLap = onLap)
    private val curve = FixCurve { ms, f -> if (!byCar) { exact.fix(ms, f); exactAt = ms } }
    private var ins = newIns()
    private var earlyAt = NEVER
    private var exactAt = NEVER
    private var carAt = NEVER
    private var byCar = false
    private var lapsBefore = 0                  // the early ones, when both were last on the same lap

    private fun newIns() = Ins { ms, f -> early.fix(ms, f); earlyAt = ms }

    /** The filter is running: up, north and the first fixes are known. */
    val live get() = ins.phase == Ins.Phase.RUNNING

    fun accel(ns: Long, x: Double, y: Double, z: Double) = ins.accel(ns, x, y, z)
    fun gyro(ns: Long, x: Double, y: Double, z: Double, rest: PhoneCal.Rest?) { ins.rest(rest); ins.gyro(ns, x, y, z) }

    /** The phone has been moved in its mount. */
    fun forget() { ins = newIns(); earlyAt = NEVER }

    fun fix(ns: Long, lat: Double, lon: Double, altM: Double?, speedMps: Double?, course: Double?, accuracyM: Double?) {
        val ms = ns / 1_000_000
        if (byCar && ms - carAt > CAR_MS) byCar = false
        ins.fix(ns, lat, lon, altM, speedMps, course, accuracyM)
        curve.fix(ms, lat, lon, speedMps, course, accuracyM)
    }

    fun carFix(ms: Long, gps: Fix, fused: Fix?) {
        byCar = true
        carAt = ms
        exact.fix(ms, gps, fused)
        exactAt = ms
    }

    fun newSession() { exact.newSession(); early.newSession() }

    fun view(now: Long): LapView {
        val e = exact.view()
        // Without fixes the clock stops where it is, rather than going back to the last one.
        val until = maxOf(exactAt + QUIET_MS, if (byCar) NEVER else earlyAt + EARLY_MS)
        val running = if (e.elapsed == null) null else (minOf(now, until) - exact.startMs) / 1000.0
        val behind = LapView(e.track, e.lap, e.lastLap, running, e.distance, e.delta, e.sectors)
        if (byCar || now - earlyAt !in 0..EARLY_MS) return behind
        val a = early.view()
        if (a.track == null || a.track != e.track) return behind
        val ahead = early.startMs - exact.startMs
        val clock = (now - early.startMs) / 1000.0
        // Over the line, and the exact one not there yet. If it never gets there, it was not a lap.
        if (ahead > SAME_MS)
            return if (clock * 1000 > CONFIRM_MS) behind
            else LapView(a.track, (e.lap ?: 0) + (if (early.laps > lapsBefore) 1 else 0), if (early.laps > lapsBefore) a.lastLap else e.lastLap, clock, a.distance, a.delta, a.sectors)
        lapsBefore = early.laps
        if (ahead < -SAME_MS) return behind
        val sectors = if ((a.sectors?.running ?: 0) > (e.sectors?.running ?: 0)) a.sectors else e.sectors
        return LapView(e.track, e.lap, e.lastLap, running, a.distance, a.delta, sectors)
    }

    private companion object {
        const val NEVER = Long.MIN_VALUE / 2
        const val CAR_MS = 1000L
        const val QUIET_MS = 3000L
        const val EARLY_MS = 500L
        /** The two never put the same crossing this far apart. */
        const val SAME_MS = 2000L
        const val CONFIRM_MS = 4000L
    }
}
