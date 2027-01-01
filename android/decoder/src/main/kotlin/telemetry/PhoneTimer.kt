// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

/**
 * Laps from the best position there is:
 *  1. the car's, while it sends them ([carFix]);
 *  2. the filter's, [Ins]: at once, as the car crosses the line;
 *  3. the curve through the phone's fixes, [FixCurve], while the filter is not
 *     running (before its calibration, or without a gyro): up to a second late.
 * One [LapEngine] gets whichever it is, so a lap may begin with one and end with
 * another. Its laps are final, and make the records and the reference.
 *
 * The laps by the curve alone are timed beside it, only to compare ([onCheck]).
 * All times are ms on one clock. Not thread safe.
 */
class PhoneTimer(
    tracks: List<TrackFile>, refs: Map<String, RefLap> = emptyMap(),
    private val onRef: (RefLap) -> Unit = {}, onLap: (LapDone) -> Unit = {},
    /** A lap timed from the fixes alone; it counts for nothing. */
    private val onCheck: (LapDone) -> Unit = {},
    /** What is known of this phone's sensors; it is improved while driving. */
    val tuning: Tuning = Tuning(),
    private val onTuned: (Tuning) -> Unit = {},
    /** All the filter knows, at each gyro reading, for the log. */
    private val onMotion: ((Motion) -> Unit)? = null,
) {
    private val check = LapEngine(tracks, refs, onLap = { if (!byCar) onCheck(it) }, learn = false)
    private val laps = LapEngine(tracks, refs, onRef = { check.reference(it); onRef(it) }, onLap = onLap)
    private var byCurve = true
    private val curve = FixCurve { ms, f ->
        check.fix(ms, f)
        // Where the filter has been already, the curve is behind the last position and is left out.
        if (byCurve && !byCar && ms > at) feed(ms, f)
    }
    private var ins = newIns()
    private var insAt = NEVER
    private var trials = tuning.trials
    private var at = NEVER                      // the last position used
    private var carAt = NEVER
    private var byCar = false

    private fun newIns() = Ins(tuning) { ms, f ->
        insAt = ms
        if (byCar && ms - carAt > CAR_MS) byCar = false
        if (!byCar && ms > at) feed(ms, f)
    }.also { it.onMotion = onMotion }

    private fun feed(ms: Long, gps: Fix, fused: Fix? = null) { laps.fix(ms, gps, fused); at = ms }

    /** The filter is running: up, north and the first fixes are known. */
    val live get() = phase == Ins.Phase.RUNNING
    val phase get() = ins.phase
    val northError get() = ins.northError

    fun accel(ns: Long, x: Double, y: Double, z: Double) = ins.accel(ns, x, y, z)
    fun gyro(ns: Long, x: Double, y: Double, z: Double, rest: PhoneCal.Rest?) { ins.rest(rest); ins.gyro(ns, x, y, z) }

    /** The phone has been moved in its mount. */
    fun forget() { ins = newIns(); insAt = NEVER }

    fun fix(ns: Long, lat: Double, lon: Double, altM: Double?, speedMps: Double?, course: Double?, accuracyM: Double?,
            speedErrorMps: Double? = null, courseErrorDeg: Double? = null) {
        val ms = ns / 1_000_000
        if (byCar && ms - carAt > CAR_MS) byCar = false
        // Asked before the filter gets this fix: if that starts it, the way up to here is still the curve's.
        byCurve = !live || ms - insAt > SILENT_MS
        ins.fix(ns, lat, lon, altM, speedMps, course, accuracyM, speedErrorMps, courseErrorDeg)
        if (tuning.trials != trials) { trials = tuning.trials; onTuned(tuning) }
        curve.fix(ms, lat, lon, speedMps, course, accuracyM)
    }

    fun carFix(ms: Long, gps: Fix, fused: Fix?) {
        byCar = true
        carAt = ms
        feed(ms, gps, fused)
    }

    fun newSession() { laps.newSession(); check.newSession() }

    fun view(now: Long): LapView {
        val e = laps.view()
        // Without positions the clock stops where it is, rather than going back to the last one.
        val running = if (e.elapsed == null) null else maxOf(0L, minOf(now, at + QUIET_MS) - laps.startMs) / 1000.0
        return LapView(e.track, e.lap, e.lastLap, running, e.distance, e.delta, e.sectors)
    }

    private companion object {
        const val NEVER = Long.MIN_VALUE / 2
        const val CAR_MS = 1000L
        const val QUIET_MS = 3000L
        /** The filter gives a position every 50 ms; this far behind a fix, its sensors have stopped. */
        const val SILENT_MS = 500L
    }
}
