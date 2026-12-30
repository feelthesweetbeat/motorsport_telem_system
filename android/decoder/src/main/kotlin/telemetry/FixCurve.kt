// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

/**
 * Fills in between the fixes of a slow GPS (a phone gives one a second): the
 * smooth path that has the position, speed and direction of both, as a point
 * every [STEP_MS] for [LapEngine.fix]. Nothing is known until the second fix, so
 * a lap shows up to a second late; its time is exact.
 *
 * [Ins] shows it at once; [PhoneTimer] puts the two together.
 */
class FixCurve(private val out: (Long, Fix) -> Unit) {
    private class At(val ms: Long, val lat: Double, val lon: Double, val v: Double, val course: Double?)
    private var last: At? = null

    /** [course] in degrees, null if the phone gives none. A fix worse than [MAX_ERROR_M] is left out. */
    fun fix(ms: Long, lat: Double, lon: Double, speedMps: Double?, course: Double?, accuracyM: Double?) {
        if (speedMps == null || (accuracyM ?: 0.0) > MAX_ERROR_M) return
        val a = last
        val b = At(ms, lat, lon, speedMps, course)
        if (a != null && ms <= a.ms) { if (a.ms - ms > 5000) last = b; return }
        last = b
        if (a == null || ms - a.ms > MAX_GAP_MS) { out(ms, Fix(lat, lon, speedMps / MPS)); return }

        val (mLat, mLon) = metresPerDegree(lat)
        val e = (b.lon - a.lon) * mLon; val n = (b.lat - a.lat) * mLat
        val s = (b.ms - a.ms) / 1000.0
        // Metres the path would cover at each end's velocity; at a crawl the direction is noise, so go straight.
        fun way(f: At): Pair<Double, Double> =
            if (f.course == null || f.v < SLOW_MPS) e to n
            else f.v * s * sin(f.course * PI / 180) to f.v * s * cos(f.course * PI / 180)
        val (ae, an) = way(a); val (be, bn) = way(b)
        val steps = max(1L, (b.ms - a.ms) / STEP_MS)
        for (i in 1..steps) {
            val z = i.toDouble() / steps
            val ha = z * (1 - z) * (1 - z); val hb = z * z * (z - 1); val h = z * z * (3 - 2 * z)
            out(a.ms + (b.ms - a.ms) * i / steps, Fix(a.lat + (ha * an + h * n + hb * bn) / mLat,
                a.lon + (ha * ae + h * e + hb * be) / mLon, (a.v + (b.v - a.v) * z) / MPS))
        }
    }

    private companion object {
        const val STEP_MS = 50L
        const val MAX_GAP_MS = 2500L
        const val MAX_ERROR_M = 25.0
        const val SLOW_MPS = 3.0
        const val MPS = 0.44704
    }
}
