// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale
import kotlin.math.abs

/** The last [SPAN_S] seconds of a three-axis sensor. [steps] are the full scales a plot may use, smallest first. */
class AxisTrace(private val steps: List<Double>) {
    class Point(val ns: Long, val v: DoubleArray)

    private val kept = ArrayDeque<Point>()
    val points: List<Point> get() = kept
    val last: Point? get() = kept.lastOrNull()

    fun add(ns: Long, x: Double, y: Double, z: Double) {
        val before = kept.lastOrNull()?.ns
        if (before != null && ns < before) kept.clear()
        else if (before != null && ns - before < MIN_GAP_NS) return     // no finer than the screen can show
        kept.addLast(Point(ns, doubleArrayOf(x, y, z)))
        while (ns - kept.first().ns > SPAN_S * 1_000_000_000L) kept.removeFirst()
    }

    /** The smallest step that holds everything on show. */
    val scale: Double get() {
        val most = kept.maxOfOrNull { p -> p.v.maxOf { abs(it) } } ?: 0.0
        return steps.firstOrNull { it >= most } ?: steps.last()
    }

    companion object {
        const val SPAN_S = 10
        private const val MIN_GAP_NS = 12_000_000L
    }
}

/** What the sensor screen says about the phone's GPS. Times are in ms on one clock. */
class PhoneGps {
    enum class Trouble(val text: String) { NO_PERMISSION("NO PERMISSION"), OFF("LOCATION OFF") }

    private var at: Long? = null
    private var lat = 0.0
    private var lon = 0.0
    private var speedMps: Double? = null
    private var accuracyM: Double? = null
    private var quality: Int? = null
    private var sats: Pair<Int, Int>? = null
    private val times = ArrayDeque<Long>()
    var trouble: Trouble? = null

    fun fix(now: Long, lat: Double, lon: Double, speedMps: Double?, accuracyM: Double?) {
        at = now; this.lat = lat; this.lon = lon; this.speedMps = speedMps; this.accuracyM = accuracyM
        times.addLast(now)
        while (now - times.first() > 5000) times.removeFirst()
    }

    fun satellites(used: Int, seen: Int) { sats = used to seen }

    /** Takes the fix quality from a GGA sentence; anything else is ignored. */
    fun nmea(line: String) {
        val f = line.split(',')
        if (f.size > 6 && f[0].length == 6 && f[0].endsWith("GGA")) quality = f[6].toIntOrNull()
    }

    /** Label and value, "-" where there is nothing current to show. */
    fun rows(now: Long): List<Pair<String, String>> {
        val live = trouble == null && at.let { it != null && now - it <= STALE_MS }
        fun put(name: String, text: String?) = name to (if (live) text else null).orDash()
        fun f(format: String, v: Double?) = v?.let { String.format(Locale.US, format, it) }
        val hz = if (times.size > 1) (times.size - 1) * 1000.0 / (times.last() - times.first()).coerceAtLeast(1) else null
        return listOf(
            "FIX" to (trouble?.text ?: if (!live) "NO FIX" else QUALITY[quality] ?: "YES"),
            "SATS" to (sats?.takeIf { trouble == null }?.let { (u, s) -> "$u of $s" }).orDash(),
            put("LAT", f("%.6f", lat)),
            put("LON", f("%.6f", lon)),
            put("SPEED", f("%.1f mph", speedMps?.let { it * 2.236936 })),
            put("ACCURACY", f("%.1f m", accuracyM)),
            put("RATE", f("%.1f Hz", hz)),
        )
    }

    private fun String?.orDash() = this ?: "-"

    private companion object {
        const val STALE_MS = 3000L
        /** GGA's numbers. 0 is left out: Android gave a position anyway. */
        val QUALITY = mapOf(1 to "GPS", 2 to "DGPS", 3 to "PPS", 4 to "RTK", 5 to "RTK FLOAT", 6 to "ESTIMATED")
    }
}
